//! A minimal, deterministic POSIX ustar writer for release tarballs: entries in sorted
//! path order, owner root:root (0:0), one fixed modification time, modes 0755 for
//! directories and executables and 0644 otherwise. Paths longer than ustar's
//! name/prefix split allows get a PAX `path` record. Regular files and directories
//! only; anything else is an error, so a symlink cannot slip into a package.

use std::fs;
use std::io::{self, Write};
use std::path::Path;

const BLOCK: usize = 512;

/// One archive member.
pub struct Entry {
    /// Path inside the archive, `/`-separated, relative.
    pub path: String,
    /// `None` for a directory.
    pub data: Option<Vec<u8>>,
    /// Permission bits.
    pub mode: u32,
}

fn octal(field: &mut [u8], value: u64) -> io::Result<()> {
    let digits = field.len() - 1;
    let text = format!("{value:0digits$o}");
    if text.len() > digits {
        return Err(io::Error::other(format!(
            "value {value} does not fit a {digits}-digit tar field"
        )));
    }
    field[..digits].copy_from_slice(text.as_bytes());
    field[digits] = 0;
    Ok(())
}

/// Splits `path` into ustar (prefix, name), if it fits.
fn split(path: &str) -> Option<(&str, &str)> {
    if path.len() <= 100 {
        return Some(("", path));
    }
    // The prefix ends at a '/', which the format drops.
    for (i, _) in path.match_indices('/') {
        let (prefix, name) = (&path[..i], &path[i + 1..]);
        if prefix.len() <= 155 && !name.is_empty() && name.len() <= 100 {
            return Some((prefix, name));
        }
    }
    None
}

fn header(
    name: &str,
    prefix: &str,
    size: u64,
    mode: u32,
    mtime: u64,
    kind: u8,
) -> io::Result<[u8; BLOCK]> {
    let mut h = [0u8; BLOCK];
    h[..name.len()].copy_from_slice(name.as_bytes());
    octal(&mut h[100..108], u64::from(mode))?;
    octal(&mut h[108..116], 0)?;
    octal(&mut h[116..124], 0)?;
    octal(&mut h[124..136], size)?;
    octal(&mut h[136..148], mtime)?;
    h[156] = kind;
    h[257..263].copy_from_slice(b"ustar\0");
    h[263..265].copy_from_slice(b"00");
    h[265..269].copy_from_slice(b"root");
    h[297..301].copy_from_slice(b"root");
    octal(&mut h[329..337], 0)?;
    octal(&mut h[337..345], 0)?;
    h[345..345 + prefix.len()].copy_from_slice(prefix.as_bytes());
    // Checksum: the header's byte sum with the checksum field read as spaces.
    h[148..156].copy_from_slice(b"        ");
    let sum: u64 = h.iter().map(|&b| u64::from(b)).sum();
    let text = format!("{sum:06o}\0 ");
    h[148..156].copy_from_slice(text.as_bytes());
    Ok(h)
}

fn pad(out: &mut impl Write, len: usize) -> io::Result<()> {
    let rem = len % BLOCK;
    if rem != 0 {
        out.write_all(&vec![0u8; BLOCK - rem])?;
    }
    Ok(())
}

/// A PAX record `"<len> path=<path>\n"`, whose length counts itself.
fn pax_record(key: &str, value: &str) -> String {
    let body = format!(" {key}={value}\n");
    let mut len = body.len() + 1;
    while format!("{len}{body}").len() != len {
        len += 1;
    }
    format!("{len}{body}")
}

/// The last `max` characters of `path` with every non-ASCII character replaced by
/// `_`: a placeholder ustar name for an entry whose real name is in a PAX record.
fn ascii_tail(path: &str, max: usize) -> String {
    let ascii: Vec<char> = path
        .chars()
        .map(|c| if c.is_ascii() && c != '\0' { c } else { '_' })
        .collect();
    ascii[ascii.len().saturating_sub(max)..].iter().collect()
}

/// Writes `entries` (any order; written sorted by path) as a tar stream.
pub fn write(out: &mut impl Write, entries: &mut [Entry], mtime: u64) -> io::Result<()> {
    entries.sort_by(|a, b| a.path.cmp(&b.path));
    for e in entries.iter() {
        let mut path = e.path.clone();
        if e.data.is_none() && !path.ends_with('/') {
            path.push('/');
        }
        if path.bytes().any(|b| b == 0) || path.starts_with('/') || path.contains("..") {
            return Err(io::Error::other(format!("bad archive path {path:?}")));
        }
        let size = e.data.as_ref().map_or(0, |d| d.len() as u64);
        let kind = if e.data.is_some() { b'0' } else { b'5' };
        let (prefix, name) = match split(&path) {
            Some(parts) => parts,
            None => {
                // The full UTF-8 path is in the PAX record; the ustar names are only
                // ASCII placeholders (never a slice that could split a character).
                let record = pax_record("path", &path);
                out.write_all(&header(
                    "PaxHeaders/path",
                    "",
                    record.len() as u64,
                    0o644,
                    mtime,
                    b'x',
                )?)?;
                out.write_all(record.as_bytes())?;
                pad(out, record.len())?;
                ("", "")
            }
        };
        let fallback;
        let name = if name.is_empty() {
            fallback = ascii_tail(&path, 100);
            fallback.as_str()
        } else {
            name
        };
        out.write_all(&header(name, prefix, size, e.mode, mtime, kind)?)?;
        if let Some(d) = &e.data {
            out.write_all(d)?;
            pad(out, d.len())?;
        }
    }
    out.write_all(&[0u8; 2 * BLOCK])
}

/// Every directory and regular file under `root`, as entries named
/// `<top>/<relative path>`. `executable` decides the mode of each file from its
/// relative path.
pub fn collect(
    root: &Path,
    top: &str,
    executable: &dyn Fn(&str) -> bool,
) -> io::Result<Vec<Entry>> {
    let mut entries = vec![Entry {
        path: top.to_owned(),
        data: None,
        mode: 0o755,
    }];
    walk(root, root, top, executable, &mut entries)?;
    Ok(entries)
}

fn walk(
    root: &Path,
    dir: &Path,
    top: &str,
    executable: &dyn Fn(&str) -> bool,
    entries: &mut Vec<Entry>,
) -> io::Result<()> {
    let mut children: Vec<_> = fs::read_dir(dir)?.collect::<Result<_, _>>()?;
    children.sort_by_key(|e| e.file_name());
    for child in children {
        let path = child.path();
        let rel = path
            .strip_prefix(root)
            .expect("under the root")
            .to_str()
            .ok_or_else(|| io::Error::other(format!("{} is not UTF-8", path.display())))?
            .replace('\\', "/");
        let kind = child.file_type()?;
        if kind.is_dir() {
            entries.push(Entry {
                path: format!("{top}/{rel}"),
                data: None,
                mode: 0o755,
            });
            walk(root, &path, top, executable, entries)?;
        } else if kind.is_file() {
            entries.push(Entry {
                path: format!("{top}/{rel}"),
                data: Some(fs::read(&path)?),
                mode: if executable(&rel) { 0o755 } else { 0o644 },
            });
        } else {
            return Err(io::Error::other(format!(
                "{} is neither a file nor a directory",
                path.display()
            )));
        }
    }
    Ok(())
}

#[cfg(test)]
mod tests {
    use super::*;

    fn field(h: &[u8], range: std::ops::Range<usize>) -> String {
        String::from_utf8_lossy(&h[range])
            .trim_end_matches('\0')
            .to_owned()
    }

    #[test]
    fn headers_are_ustar_with_a_valid_checksum() {
        let mut out = Vec::new();
        let mut entries = vec![
            Entry {
                path: "top/bin/sim".into(),
                data: Some(b"abc".to_vec()),
                mode: 0o755,
            },
            Entry {
                path: "top".into(),
                data: None,
                mode: 0o755,
            },
        ];
        write(&mut out, &mut entries, 1_700_000_000).unwrap();
        // Directory first (sorted), then the file with its data padded to a block,
        // then two zero blocks.
        assert_eq!(out.len(), BLOCK * 5);
        let dir = &out[..BLOCK];
        assert_eq!(field(dir, 0..100), "top/");
        assert_eq!(dir[156], b'5');
        let file = &out[BLOCK..2 * BLOCK];
        assert_eq!(field(file, 0..100), "top/bin/sim");
        assert_eq!(field(file, 100..108), "0000755");
        assert_eq!(field(file, 124..136), "00000000003");
        assert_eq!(field(file, 136..148), format!("{:011o}", 1_700_000_000));
        assert_eq!(&file[257..263], b"ustar\0");
        let mut copy = file.to_vec();
        copy[148..156].copy_from_slice(b"        ");
        let sum: u64 = copy.iter().map(|&b| u64::from(b)).sum();
        assert_eq!(field(file, 148..154), format!("{sum:06o}"));
        assert_eq!(&out[2 * BLOCK..2 * BLOCK + 3], b"abc");
        assert!(out[3 * BLOCK..].iter().all(|&b| b == 0));
    }

    #[test]
    fn long_paths_use_the_prefix_then_pax() {
        let long = format!("{}/{}", "d".repeat(120), "f".repeat(90));
        assert_eq!(split(&long), Some((&long[..120], &long[121..])));
        let too_long = format!("{}/{}", "d".repeat(200), "f".repeat(90));
        assert_eq!(split(&too_long), None);
        let mut out = Vec::new();
        let mut entries = vec![Entry {
            path: too_long.clone(),
            data: Some(vec![1]),
            mode: 0o644,
        }];
        write(&mut out, &mut entries, 0).unwrap();
        assert_eq!(out[156], b'x');
        let record = String::from_utf8_lossy(&out[BLOCK..2 * BLOCK]);
        let expected = pax_record("path", &too_long);
        assert!(record.starts_with(&expected));
        let len: usize = expected.split(' ').next().unwrap().parse().unwrap();
        assert_eq!(len, expected.len());
    }

    /// Multibyte characters at every offset of a PAX-length path: no panic, the record
    /// holds the exact path, and system tar reads it back (review fix).
    #[test]
    fn long_unicode_paths_do_not_split_characters() {
        for shift in 0..4 {
            let path = format!(
                "{}{}/{}",
                "a".repeat(shift),
                "é".repeat(120),
                "ü".repeat(60)
            );
            assert_eq!(split(&path), None);
            let mut out = Vec::new();
            let mut entries = vec![Entry {
                path: path.clone(),
                data: Some(vec![7]),
                mode: 0o644,
            }];
            write(&mut out, &mut entries, 0).unwrap();
            let record = &out[BLOCK..2 * BLOCK];
            let expected = pax_record("path", &path);
            assert_eq!(&record[..expected.len()], expected.as_bytes());
            let name = &out[2 * BLOCK..2 * BLOCK + 100];
            assert!(name.is_ascii());
            if shift == 0
                && let Ok(listed) = std::process::Command::new("tar")
                    .arg("-tf")
                    .arg("-")
                    .stdin(std::process::Stdio::piped())
                    .stdout(std::process::Stdio::piped())
                    .spawn()
                    .and_then(|mut child| {
                        use std::io::Write as _;
                        child.stdin.take().unwrap().write_all(&out)?;
                        child.wait_with_output()
                    })
            {
                // macOS bsdtar prints names decomposed (NFD).
                let nfd = path.replace('é', "e\u{301}").replace('ü', "u\u{308}");
                let listed = String::from_utf8_lossy(&listed.stdout).trim().to_owned();
                assert!(listed == path || listed == nfd, "{listed}");
            }
        }
    }

    #[test]
    fn unsafe_paths_are_refused() {
        for path in ["/abs", "a/../b"] {
            let mut entries = vec![Entry {
                path: path.into(),
                data: Some(vec![]),
                mode: 0o644,
            }];
            assert!(write(&mut Vec::new(), &mut entries, 0).is_err());
        }
    }
}
