//! The estimate as text.

use std::fmt::Write as _;

use super::model::{Estimate, Verdict};

/// A load as a percentage.
fn percent(x: f64) -> String {
    format!("{:.0} %", 100.0 * x)
}

fn capital(s: &str) -> String {
    let mut chars = s.chars();
    chars
        .next()
        .map_or_else(String::new, |c| c.to_uppercase().chain(chars).collect())
}

impl Estimate {
    /// The answer in one or two sentences.
    pub fn answer(&self) -> String {
        let need = if self.limit.ends_with('s') && !self.limit.starts_with("delivery") {
            "need"
        } else {
            "needs"
        };
        let mut limit = format!(
            "{} {need} {} of real time",
            capital(&self.limit),
            percent(self.load)
        );
        if self.limit == self.loads[0].name {
            let (what, load) = self.thread_parts[0];
            let _ = write!(
                limit,
                ", {} of that for {what}",
                percent(load / self.load.max(1e-9))
            );
        }
        match self.verdict {
            Verdict::Yes => format!("Yes. {limit}."),
            Verdict::Marginal => {
                format!("Marginal. {limit}, so other work on the machine can make it fall behind.")
            }
            Verdict::No => format!("No: {:.2} times too slow. {limit}.", self.load),
        }
    }

    /// Where the rates come from.
    pub fn basis(&self) -> &'static str {
        if self.measured {
            "with the measured machine profile"
        } else {
            "an estimate for an unmeasured machine; measure it with `sim bench --profile <file>`"
        }
    }

    /// The whole estimate, indented by two.
    pub fn text(&self) -> String {
        let mut out = format!("  {}\n", self.answer());
        if self.surveyed_s < self.total_s {
            let _ = writeln!(
                out,
                "  From the first {:.3} s of {:.3} s; `sim dry-run` looks at the whole scenario.",
                self.surveyed_s, self.total_s
            );
        }
        for u in &self.useless {
            let _ = writeln!(out, "  {u}");
        }
        if self.verdict != Verdict::Yes {
            if self.fixes.is_empty() {
                out.push_str("  No change was found that is enough.\n");
            } else {
                out.push_str(match self.fixes.len() {
                    1 => "  This is enough:\n",
                    _ => "  Any one of these is enough:\n",
                });
            }
            for f in &self.fixes {
                let _ = writeln!(out, "    - {f}");
            }
        }
        out.push_str("  Load (mean, busiest stretch):\n");
        for l in &self.loads {
            // Nothing to say about a resource the scenario does not use.
            if l.busiest >= 0.005 {
                let _ = writeln!(
                    out,
                    "    {:<34} {:>7} {:>7}",
                    capital(&l.name),
                    percent(l.mean),
                    percent(l.busiest)
                );
            }
        }
        for (name, load) in &self.memory {
            let _ = writeln!(
                out,
                "    {:<34} {:>7}",
                format!("Memory of {name}"),
                percent(*load)
            );
        }
        out
    }
}
