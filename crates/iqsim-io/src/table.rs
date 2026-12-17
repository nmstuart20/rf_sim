//! Column tables written as Parquet files (the truth-log export, contracts §18.1).
//!
//! A [`Table`] is a list of named, equally long columns of a few logical types. It is
//! written as one Parquet file with one row group, uncompressed, PLAIN encoding, no
//! dictionary, no statistics and no bloom filters, with a caller-chosen `created_by`
//! string and no key-value metadata. The same table and `created_by` give the same
//! bytes, so an export can be hashed and compared on replay.
//!
//! Types map to Parquet as follows (all columns are `required` unless the column is
//! optional, which is `optional` with definition level 0 for null):
//!
//! | [`ColumnData`] | physical | logical |
//! | --- | --- | --- |
//! | `Int64` / `OptInt64` | INT64 | INTEGER(64, signed) |
//! | `UInt64` / `OptUInt64` | INT64 (two's-complement bits) | INTEGER(64, unsigned) |
//! | `Float64` / `OptFloat64` | DOUBLE | none |
//! | `Bool` | BOOLEAN | none |
//! | `Utf8` / `OptUtf8` | BYTE_ARRAY | STRING |
//!
//! [`read_parquet`] reads such a file back (any file whose columns use these types), for
//! tests and for scoring against truth.

use std::sync::Arc;

use parquet::basic::{Compression, Encoding, LogicalType, Repetition, Type as PhysicalType};
use parquet::data_type::{BoolType, ByteArray, ByteArrayType, DoubleType, Int64Type};
use parquet::file::properties::{EnabledStatistics, WriterProperties, WriterVersion};
use parquet::file::reader::{FileReader, SerializedFileReader};
use parquet::file::writer::SerializedFileWriter;
use parquet::record::Field;
use parquet::schema::types::Type;

use crate::IoError;

/// One column's values.
#[derive(Clone, Debug, PartialEq)]
pub enum ColumnData {
    /// Signed 64-bit integers.
    Int64(Vec<i64>),
    /// Unsigned 64-bit integers.
    UInt64(Vec<u64>),
    /// Doubles.
    Float64(Vec<f64>),
    /// Booleans.
    Bool(Vec<bool>),
    /// UTF-8 strings.
    Utf8(Vec<String>),
    /// Signed 64-bit integers or null.
    OptInt64(Vec<Option<i64>>),
    /// Unsigned 64-bit integers or null.
    OptUInt64(Vec<Option<u64>>),
    /// Doubles or null.
    OptFloat64(Vec<Option<f64>>),
    /// Strings or null.
    OptUtf8(Vec<Option<String>>),
}

impl ColumnData {
    /// Number of values (rows).
    pub fn len(&self) -> usize {
        match self {
            Self::Int64(v) => v.len(),
            Self::UInt64(v) => v.len(),
            Self::Float64(v) => v.len(),
            Self::Bool(v) => v.len(),
            Self::Utf8(v) => v.len(),
            Self::OptInt64(v) => v.len(),
            Self::OptUInt64(v) => v.len(),
            Self::OptFloat64(v) => v.len(),
            Self::OptUtf8(v) => v.len(),
        }
    }

    /// Whether the column has no values.
    pub fn is_empty(&self) -> bool {
        self.len() == 0
    }

    fn optional(&self) -> bool {
        matches!(
            self,
            Self::OptInt64(_) | Self::OptUInt64(_) | Self::OptFloat64(_) | Self::OptUtf8(_)
        )
    }

    fn empty_like(&self) -> Self {
        match self {
            Self::Int64(_) => Self::Int64(Vec::new()),
            Self::UInt64(_) => Self::UInt64(Vec::new()),
            Self::Float64(_) => Self::Float64(Vec::new()),
            Self::Bool(_) => Self::Bool(Vec::new()),
            Self::Utf8(_) => Self::Utf8(Vec::new()),
            Self::OptInt64(_) => Self::OptInt64(Vec::new()),
            Self::OptUInt64(_) => Self::OptUInt64(Vec::new()),
            Self::OptFloat64(_) => Self::OptFloat64(Vec::new()),
            Self::OptUtf8(_) => Self::OptUtf8(Vec::new()),
        }
    }
}

/// A named column.
#[derive(Clone, Debug, PartialEq)]
pub struct Column {
    /// Column name: ASCII letters, digits and `_`, not starting with a digit.
    pub name: String,
    /// Values.
    pub data: ColumnData,
}

/// Equally long named columns.
#[derive(Clone, Debug, Default, PartialEq)]
pub struct Table {
    columns: Vec<Column>,
}

impl Table {
    /// An empty table (no columns).
    pub fn new() -> Self {
        Self::default()
    }

    /// Appends a column. It must have a valid, unused name and as many values as the
    /// columns before it.
    pub fn push(&mut self, name: &str, data: ColumnData) -> Result<(), IoError> {
        let valid = !name.is_empty()
            && !name.as_bytes()[0].is_ascii_digit()
            && name.bytes().all(|b| b.is_ascii_alphanumeric() || b == b'_');
        if !valid {
            return Err(IoError::invalid(format!("invalid column name \"{name}\"")));
        }
        if self.columns.iter().any(|c| c.name == name) {
            return Err(IoError::invalid(format!("duplicate column \"{name}\"")));
        }
        if let Some(first) = self.columns.first()
            && first.data.len() != data.len()
        {
            return Err(IoError::invalid(format!(
                "column \"{name}\" has {} values; the table has {} rows",
                data.len(),
                first.data.len()
            )));
        }
        self.columns.push(Column {
            name: name.to_owned(),
            data,
        });
        Ok(())
    }

    /// The same as [`Self::push`], returning the table (builder style).
    pub fn with(mut self, name: &str, data: ColumnData) -> Result<Self, IoError> {
        self.push(name, data)?;
        Ok(self)
    }

    /// The columns, in order.
    pub fn columns(&self) -> &[Column] {
        &self.columns
    }

    /// The column called `name`.
    pub fn column(&self, name: &str) -> Option<&ColumnData> {
        self.columns
            .iter()
            .find(|c| c.name == name)
            .map(|c| &c.data)
    }

    /// Number of rows (0 without columns).
    pub fn rows(&self) -> usize {
        self.columns.first().map_or(0, |c| c.data.len())
    }
}

fn parquet_err(context: &str, e: parquet::errors::ParquetError) -> IoError {
    IoError::Io {
        path: None,
        kind: std::io::ErrorKind::InvalidData,
        message: format!("{context}: {e}"),
    }
}

fn field_type(c: &Column) -> Result<Type, IoError> {
    let (physical, logical) = match &c.data {
        ColumnData::Int64(_) | ColumnData::OptInt64(_) => {
            (PhysicalType::INT64, Some(LogicalType::integer(64, true)))
        }
        ColumnData::UInt64(_) | ColumnData::OptUInt64(_) => {
            (PhysicalType::INT64, Some(LogicalType::integer(64, false)))
        }
        ColumnData::Float64(_) | ColumnData::OptFloat64(_) => (PhysicalType::DOUBLE, None),
        ColumnData::Bool(_) => (PhysicalType::BOOLEAN, None),
        ColumnData::Utf8(_) | ColumnData::OptUtf8(_) => {
            (PhysicalType::BYTE_ARRAY, Some(LogicalType::String))
        }
    };
    let repetition = if c.data.optional() {
        Repetition::OPTIONAL
    } else {
        Repetition::REQUIRED
    };
    Type::primitive_type_builder(&c.name, physical)
        .with_repetition(repetition)
        .with_logical_type(logical)
        .build()
        .map_err(|e| parquet_err("schema", e))
}

/// Definition levels and the present values of an optional column.
fn split<T: Clone>(v: &[Option<T>]) -> (Vec<i16>, Vec<T>) {
    let levels = v.iter().map(|x| i16::from(x.is_some())).collect();
    let values = v.iter().filter_map(Clone::clone).collect();
    (levels, values)
}

/// Writes `table` as Parquet bytes (module docs: deterministic layout).
pub fn write_parquet(table: &Table, created_by: &str) -> Result<Vec<u8>, IoError> {
    let fields = table
        .columns
        .iter()
        .map(|c| field_type(c).map(Arc::new))
        .collect::<Result<Vec<_>, _>>()?;
    let schema = Type::group_type_builder("iqsim")
        .with_fields(fields)
        .build()
        .map_err(|e| parquet_err("schema", e))?;
    let props = WriterProperties::builder()
        .set_created_by(created_by.to_owned())
        .set_writer_version(WriterVersion::PARQUET_1_0)
        .set_compression(Compression::UNCOMPRESSED)
        .set_dictionary_enabled(false)
        .set_encoding(Encoding::PLAIN)
        .set_statistics_enabled(EnabledStatistics::None)
        .set_bloom_filter_enabled(false)
        .build();
    let mut out = Vec::new();
    let mut writer = SerializedFileWriter::new(&mut out, Arc::new(schema), Arc::new(props))
        .map_err(|e| parquet_err("writer", e))?;
    let mut group = writer
        .next_row_group()
        .map_err(|e| parquet_err("row group", e))?;
    for c in &table.columns {
        let mut col = group
            .next_column()
            .map_err(|e| parquet_err("column", e))?
            .ok_or_else(|| IoError::invalid("schema and columns disagree"))?;
        let w = |e| parquet_err(&c.name, e);
        match &c.data {
            ColumnData::Int64(v) => {
                col.typed::<Int64Type>()
                    .write_batch(v, None, None)
                    .map_err(w)?;
            }
            ColumnData::UInt64(v) => {
                // INTEGER(64, unsigned) stores the two's-complement bits in INT64.
                let bits: Vec<i64> = v.iter().map(|&x| x as i64).collect();
                col.typed::<Int64Type>()
                    .write_batch(&bits, None, None)
                    .map_err(w)?;
            }
            ColumnData::Float64(v) => {
                col.typed::<DoubleType>()
                    .write_batch(v, None, None)
                    .map_err(w)?;
            }
            ColumnData::Bool(v) => {
                col.typed::<BoolType>()
                    .write_batch(v, None, None)
                    .map_err(w)?;
            }
            ColumnData::Utf8(v) => {
                let b: Vec<ByteArray> = v.iter().map(|s| ByteArray::from(s.as_str())).collect();
                col.typed::<ByteArrayType>()
                    .write_batch(&b, None, None)
                    .map_err(w)?;
            }
            ColumnData::OptInt64(v) => {
                let (d, x) = split(v);
                col.typed::<Int64Type>()
                    .write_batch(&x, Some(&d), None)
                    .map_err(w)?;
            }
            ColumnData::OptUInt64(v) => {
                let (d, x) = split(v);
                let bits: Vec<i64> = x.iter().map(|&x| x as i64).collect();
                col.typed::<Int64Type>()
                    .write_batch(&bits, Some(&d), None)
                    .map_err(w)?;
            }
            ColumnData::OptFloat64(v) => {
                let (d, x) = split(v);
                col.typed::<DoubleType>()
                    .write_batch(&x, Some(&d), None)
                    .map_err(w)?;
            }
            ColumnData::OptUtf8(v) => {
                let (d, x) = split(v);
                let b: Vec<ByteArray> = x.iter().map(|s| ByteArray::from(s.as_str())).collect();
                col.typed::<ByteArrayType>()
                    .write_batch(&b, Some(&d), None)
                    .map_err(w)?;
            }
        }
        col.close().map_err(|e| parquet_err(&c.name, e))?;
    }
    group.close().map_err(|e| parquet_err("row group", e))?;
    writer.close().map_err(|e| parquet_err("footer", e))?;
    Ok(out)
}

/// Reads a Parquet file written with the types of [`ColumnData`] (flat schema).
pub fn read_parquet(bytes: &[u8]) -> Result<Table, IoError> {
    let reader = SerializedFileReader::new(bytes::Bytes::copy_from_slice(bytes))
        .map_err(|e| parquet_err("reader", e))?;
    let schema = reader.metadata().file_metadata().schema_descr_ptr();
    let mut table = Table::new();
    for col in schema.columns() {
        let optional = col.self_type().get_basic_info().repetition() == Repetition::OPTIONAL;
        let unsigned = matches!(
            col.logical_type_ref(),
            Some(LogicalType::Integer(i)) if !i.is_signed
        );
        let data = match (col.physical_type(), optional, unsigned) {
            (PhysicalType::INT64, false, false) => ColumnData::Int64(Vec::new()),
            (PhysicalType::INT64, false, true) => ColumnData::UInt64(Vec::new()),
            (PhysicalType::INT64, true, false) => ColumnData::OptInt64(Vec::new()),
            (PhysicalType::INT64, true, true) => ColumnData::OptUInt64(Vec::new()),
            (PhysicalType::DOUBLE, false, _) => ColumnData::Float64(Vec::new()),
            (PhysicalType::DOUBLE, true, _) => ColumnData::OptFloat64(Vec::new()),
            (PhysicalType::BOOLEAN, false, _) => ColumnData::Bool(Vec::new()),
            (PhysicalType::BYTE_ARRAY, false, _) => ColumnData::Utf8(Vec::new()),
            (PhysicalType::BYTE_ARRAY, true, _) => ColumnData::OptUtf8(Vec::new()),
            (t, _, _) => {
                return Err(IoError::invalid(format!(
                    "column \"{}\" has an unsupported type {t:?}",
                    col.name()
                )));
            }
        };
        table.push(col.name(), data.empty_like())?;
    }
    let rows = reader
        .get_row_iter(None)
        .map_err(|e| parquet_err("rows", e))?;
    for row in rows {
        let row = row.map_err(|e| parquet_err("row", e))?;
        for (c, (name, field)) in table.columns.iter_mut().zip(row.get_column_iter()) {
            let bad = || {
                IoError::invalid(format!(
                    "column \"{name}\" holds {field:?}, which does not match its type"
                ))
            };
            match (&mut c.data, field) {
                (ColumnData::Int64(v), Field::Long(x)) => v.push(*x),
                (ColumnData::UInt64(v), Field::ULong(x)) => v.push(*x),
                (ColumnData::Float64(v), Field::Double(x)) => v.push(*x),
                (ColumnData::Bool(v), Field::Bool(x)) => v.push(*x),
                (ColumnData::Utf8(v), Field::Str(x)) => v.push(x.clone()),
                (ColumnData::OptInt64(v), Field::Long(x)) => v.push(Some(*x)),
                (ColumnData::OptUInt64(v), Field::ULong(x)) => v.push(Some(*x)),
                (ColumnData::OptFloat64(v), Field::Double(x)) => v.push(Some(*x)),
                (ColumnData::OptUtf8(v), Field::Str(x)) => v.push(Some(x.clone())),
                (ColumnData::OptInt64(v), Field::Null) => v.push(None),
                (ColumnData::OptUInt64(v), Field::Null) => v.push(None),
                (ColumnData::OptFloat64(v), Field::Null) => v.push(None),
                (ColumnData::OptUtf8(v), Field::Null) => v.push(None),
                _ => return Err(bad()),
            }
        }
    }
    Ok(table)
}

#[cfg(test)]
mod tests {
    use super::*;

    fn sample() -> Table {
        Table::new()
            .with("id", ColumnData::UInt64(vec![0, 1, u64::MAX]))
            .and_then(|t| t.with("t_ps", ColumnData::Int64(vec![i64::MIN, -1, i64::MAX])))
            .and_then(|t| t.with("x", ColumnData::Float64(vec![1.5, -0.0, 1e300])))
            .and_then(|t| t.with("on", ColumnData::Bool(vec![true, false, true])))
            .and_then(|t| {
                t.with(
                    "name",
                    ColumnData::Utf8(vec!["a".into(), String::new(), "größe".into()]),
                )
            })
            .and_then(|t| t.with("oi", ColumnData::OptInt64(vec![Some(-5), None, Some(7)])))
            .and_then(|t| {
                t.with(
                    "ou",
                    ColumnData::OptUInt64(vec![None, Some(u64::MAX), None]),
                )
            })
            .and_then(|t| t.with("of", ColumnData::OptFloat64(vec![Some(2.0), None, None])))
            .and_then(|t| {
                t.with(
                    "os",
                    ColumnData::OptUtf8(vec![None, Some("b".into()), Some(String::new())]),
                )
            })
            .expect("valid table")
    }

    #[test]
    fn round_trip_and_deterministic_bytes() {
        let t = sample();
        let a = write_parquet(&t, "iqsim test").unwrap();
        let b = write_parquet(&t, "iqsim test").unwrap();
        assert_eq!(a, b);
        assert_eq!(&a[..4], b"PAR1");
        assert_eq!(&a[a.len() - 4..], b"PAR1");
        let back = read_parquet(&a).unwrap();
        assert_eq!(back, t);
        assert_eq!(back.rows(), 3);
        // created_by is part of the bytes, nothing else varies.
        assert_ne!(write_parquet(&t, "iqsim other").unwrap(), a);
    }

    #[test]
    fn empty_tables_round_trip() {
        let t = Table::new()
            .with("id", ColumnData::UInt64(Vec::new()))
            .and_then(|t| t.with("s", ColumnData::OptUtf8(Vec::new())))
            .unwrap();
        let back = read_parquet(&write_parquet(&t, "x").unwrap()).unwrap();
        assert_eq!(back, t);
        assert_eq!(back.rows(), 0);
    }

    #[test]
    fn invalid_tables_are_rejected() {
        let t = Table::new()
            .with("a", ColumnData::Int64(vec![1, 2]))
            .unwrap();
        assert!(t.clone().with("b", ColumnData::Int64(vec![1])).is_err());
        assert!(t.clone().with("a", ColumnData::Int64(vec![1, 2])).is_err());
        assert!(t.clone().with("1a", ColumnData::Int64(vec![1, 2])).is_err());
        assert!(
            t.clone()
                .with("a-b", ColumnData::Int64(vec![1, 2]))
                .is_err()
        );
        assert!(t.with("", ColumnData::Int64(vec![1, 2])).is_err());
        assert!(read_parquet(b"not parquet").is_err());
    }
}
