//! Arithmetic and logic expressions used in programs, e.g. `count < 3 and in1`.
use std::collections::BTreeMap;

pub type Vars = BTreeMap<String, f64>;

#[derive(Clone, Debug, PartialEq)]
enum Tok { Num(f64), Id(String), Op(&'static str) }

const OPS: [&str; 14] = ["<=", ">=", "==", "!=", "<", ">", "+", "-", "*", "/", "%", "(", ")", "="];

fn lex(s: &str) -> Result<Vec<Tok>, String> {
    let mut out = vec![];
    let mut rest = s.trim_start();
    'outer: while let Some(c) = rest.chars().next() {
        if c.is_ascii_digit() || c == '.' {
            let n = rest.find(|c: char| !c.is_ascii_digit() && c != '.').unwrap_or(rest.len());
            out.push(Tok::Num(rest[..n].parse().map_err(|_| format!("bad number '{}'", &rest[..n]))?));
            rest = rest[n..].trim_start();
            continue;
        }
        if c.is_alphabetic() || c == '_' {
            let n = rest.find(|c: char| !c.is_alphanumeric() && c != '_').unwrap_or(rest.len());
            out.push(match &rest[..n].to_lowercase()[..] {
                "and" => Tok::Op("and"), "or" => Tok::Op("or"), "not" => Tok::Op("not"),
                "true" => Tok::Num(1.0), "false" => Tok::Num(0.0),
                _ => Tok::Id(rest[..n].to_string()),
            });
            rest = rest[n..].trim_start();
            continue;
        }
        for op in OPS {
            if let Some(r) = rest.strip_prefix(op) {
                out.push(Tok::Op(if op == "=" { "==" } else { op }));
                rest = r.trim_start();
                continue 'outer;
            }
        }
        return Err(format!("unexpected '{c}'"));
    }
    Ok(out)
}

struct Parser<'a> { t: Vec<Tok>, i: usize, depth: usize, vars: &'a Vars }

impl Parser<'_> {
    fn op(&mut self, set: &[&'static str]) -> Option<&'static str> {
        if let Some(Tok::Op(o)) = self.t.get(self.i) && set.contains(o) { self.i += 1; return Some(o); }
        None
    }
    fn level(&mut self, l: usize) -> Result<f64, String> {
        const L: [&[&str]; 5] = [&["or"], &["and"], &["<=", ">=", "==", "!=", "<", ">"], &["+", "-"], &["*", "/", "%"]];
        if l == L.len() { return self.unary(); }
        let mut a = self.level(l + 1)?;
        while let Some(o) = self.op(L[l]) {
            let b = self.level(l + 1)?;
            let f = |x: bool| x as u8 as f64;
            a = match o {
                "or" => f(a != 0.0 || b != 0.0), "and" => f(a != 0.0 && b != 0.0),
                "<=" => f(a <= b), ">=" => f(a >= b), "<" => f(a < b), ">" => f(a > b),
                "==" => f((a - b).abs() < 1e-9), "!=" => f((a - b).abs() >= 1e-9),
                "+" => a + b, "-" => a - b, "*" => a * b,
                _ if b == 0.0 => return Err("division by zero".into()),
                "/" => a / b, _ => a % b,
            };
        }
        Ok(a)
    }
    fn unary(&mut self) -> Result<f64, String> {
        self.depth += 1;
        if self.depth > 64 { return Err("expression too deep".into()); }
        let r = if self.op(&["-"]).is_some() { self.unary().map(|v| -v) }
        else if self.op(&["not"]).is_some() { self.unary().map(|v| (v == 0.0) as u8 as f64) }
        else if self.op(&["("]).is_some() {
            let v = self.level(0)?;
            self.op(&[")"]).ok_or("missing )")?;
            Ok(v)
        } else {
            let t = self.t.get(self.i).cloned();
            self.i += 1;
            match t {
                Some(Tok::Num(n)) => Ok(n),
                Some(Tok::Id(s)) => self.vars.get(&s).copied().ok_or(format!("unknown variable '{s}'")),
                _ => Err("incomplete expression".into()),
            }
        };
        self.depth -= 1;
        r
    }
}

pub fn eval(s: &str, vars: &Vars) -> Result<f64, String> {
    let mut p = Parser { t: lex(s)?, i: 0, depth: 0, vars };
    let v = p.level(0)?;
    if p.i != p.t.len() { return Err(format!("unexpected text in '{s}'")); }
    if v.is_finite() { Ok(v) } else { Err("result is not a number".into()) }
}
