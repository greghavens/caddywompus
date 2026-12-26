use super::*;
use Value::{Array, Int, Real};
use std::cmp::Ordering;

fn digits(bytes: &[u8]) -> usize {
    bytes.iter().take_while(|c| c.is_ascii_digit()).count()
}
fn natural(mut x: &[u8], mut y: &[u8]) -> Ordering {
    while !x.is_empty() && !y.is_empty() {
        let (a, b) = (digits(x), digits(y));
        if a != 0 && b != 0 {
            let n = |s: &[u8]| s.iter().take_while(|c| **c == b'0').count();
            let (u, v) = (&x[n(&x[..a])..a], &y[n(&y[..b])..b]);
            let cmp = u.len().cmp(&v.len()).then_with(|| u.cmp(v));
            if cmp != Ordering::Equal {
                return cmp;
            }
            x = &x[a..];
            y = &y[b..]
        } else {
            if x[0] != y[0] {
                return x[0].cmp(&y[0]);
            }
            x = &x[1..];
            y = &y[1..]
        }
    }
    x.len().cmp(&y.len())
}
fn decimal(s: &str) -> f64 {
    let s = s.trim_start();
    let a = s.as_bytes();
    let mut i = usize::from(matches!(a.first(), Some(b'+' | b'-')));
    i += digits(&a[i..]);
    if a.get(i) == Some(&b'.') {
        i += 1;
        i += digits(&a[i..])
    }
    if matches!(a.get(i), Some(b'e' | b'E')) {
        let mark = i;
        i += 1;
        if matches!(a.get(i), Some(b'+' | b'-')) {
            i += 1
        }
        let count = digits(&a[i..]);
        if count == 0 { i = mark } else { i += count }
    }
    s[..i].parse().unwrap_or_default()
}
fn integer(s: &str) -> i32 {
    let s = s.trim_start();
    let neg = s.starts_with('-');
    let s = s.strip_prefix(['+', '-']).unwrap_or(s);
    let (s, radix) = if let Some(hex) = s.strip_prefix("0x").or_else(|| s.strip_prefix("0X")) {
        (hex, 16)
    } else if s.starts_with('0') {
        (s, 8)
    } else {
        (s, 10)
    };
    let mut x = 0i32;
    for d in s.chars().map_while(|c| c.to_digit(radix)) {
        x = x
            .saturating_mul(radix as i32)
            .saturating_add(if neg { -(d as i32) } else { d as i32 })
    }
    x
}
fn array(v: &Value) -> &[Value] {
    if let Array(a) = v { a } else { &[] }
}
impl Vm<'_> {
    fn sort(&mut self, v: &[Value], refs: &BTreeMap<usize, Slot>, pos: Pos) -> Result<Value> {
        let count = v[0].int() as usize;
        let start = if v.len() == 2 { 1 } else { 2 };
        if count > 1_048_576 || v[start..].iter().any(|x| array(x).len() < count) {
            return Err(self.err(pos, "invalid sort range"));
        }
        let mut order: Vec<_> = (0..count).collect();
        order.sort_by(|&i,&j|{
 for (k,key) in v.iter().enumerate().skip(start){
 let a=array(key);
 let numeric=matches!(refs[&k].var,VarRef::Global(id) if self.p.globals[id as usize].1)||matches!(refs[&k].var,VarRef::Local(id) if self.numeric.contains(&id));
 let cmp=if numeric{natural(a[i].bytes(),a[j].bytes())}else{a[i].compare(&a[j]).unwrap_or(Ordering::Equal)};
 if cmp!=Ordering::Equal{return cmp}
 }
 Ordering::Equal
 });
        let mut result = array(&v[1]).to_vec();
        if start == 1 {
            for (i, j) in order.into_iter().enumerate() {
                result[i] = array(&v[1])[j].clone()
            }
        } else {
            result.resize(result.len().max(count), Int(0));
            for (i, j) in order.into_iter().enumerate() {
                result[i] = Int(j as i32)
            }
        }
        self.write(&refs[&1], Array(Rc::new(result)));
        Ok(Value::Void)
    }
    pub(super) fn function(
        &mut self,
        b: B,
        v: &[Value],
        refs: &BTreeMap<usize, Slot>,
        pos: Pos,
    ) -> Result<Value> {
        let first = v.first().unwrap_or(&Value::Void);
        let x = first.int();
        let a = first.real();
        let c = x as u8;
        let s = first.bytes();
        let test = |p: bool| Int(p as i32);
        let i = |k: usize| v.get(k).map(Value::int).unwrap_or_default();
        let start = |k: usize| i(k).max(0) as usize;
        let offset = if i(2) < 0 {
            s.len()
                .checked_sub(i(2).unsigned_abs() as usize)
                .unwrap_or(usize::MAX)
        } else {
            start(2)
        };
        if match b {
            B::Acos | B::Asin => a.abs() > 1.,
            B::Log | B::Log10 => a <= 0.,
            B::Sqrt => a < 0.,
            B::Pow => a.powf(v[1].real()).is_nan(),
            _ => false,
        } {
            return Err(self.err(pos, format!("invalid argument to {}({a})", b.name())));
        }
        Ok(match b {
            B::IsAlnum => test(c.is_ascii_alphanumeric()),
            B::IsAlpha => test(c.is_ascii_alphabetic()),
            B::IsCntrl => test(c.is_ascii_control()),
            B::IsDigit => test(c.is_ascii_digit()),
            B::IsGraph => test(c.is_ascii_graphic()),
            B::IsLower => test(c.is_ascii_lowercase()),
            B::IsPrint => test(c.is_ascii_graphic() || c == b' '),
            B::IsPunct => test(c.is_ascii_punctuation()),
            B::IsSpace => test(c.is_ascii_whitespace() || c == 11),
            B::IsUpper => test(c.is_ascii_uppercase()),
            B::IsXdigit => test(c.is_ascii_hexdigit()),
            B::ToLower => Int(c.to_ascii_lowercase() as i32),
            B::ToUpper => Int(c.to_ascii_uppercase() as i32),
            B::Abs => {
                if matches!(first, Real(_)) {
                    Real(a.abs())
                } else {
                    Int(x.wrapping_abs())
                }
            }
            B::Acos => Real(a.acos()),
            B::Asin => Real(a.asin()),
            B::Atan => Real(a.atan()),
            B::Ceil => Real(a.ceil()),
            B::Cos => Real(a.cos()),
            B::Exp => Real(a.exp()),
            B::Floor => Real(a.floor()),
            B::Frac => Real(a.fract()),
            B::Log => Real(a.ln()),
            B::Log10 => Real(a.log10()),
            B::Pow => Real(a.powf(v[1].real())),
            B::Round => Real(a.round()),
            B::Sin => Real(a.sin()),
            B::Sqrt => Real(a.sqrt()),
            B::Tan => Real(a.tan()),
            B::Trunc => Real(a.trunc()),
            B::Max | B::Min => {
                let y = v[1].real();
                let n = if b == B::Max { a.max(y) } else { a.min(y) };
                if v.iter().any(|x| matches!(x, Real(_))) {
                    Real(n)
                } else {
                    Int(n as i32)
                }
            }
            B::Mm2u
            | B::Mic2u
            | B::Inch2u
            | B::Mil2u
            | B::U2mm
            | B::U2mic
            | B::U2inch
            | B::U2mil => {
                let unit = match b {
                    B::Mm2u | B::U2mm => 320000.,
                    B::Mic2u | B::U2mic => 320.,
                    B::Inch2u | B::U2inch => 8128000.,
                    _ => 8128.,
                };
                if matches!(b, B::Mm2u | B::Mic2u | B::Inch2u | B::Mil2u) {
                    Int((a * unit).round() as i32)
                } else {
                    Real(a / unit)
                }
            }
            B::StrLwr => Value::string(s.to_ascii_lowercase()),
            B::StrUpr => Value::string(s.to_ascii_uppercase()),
            B::StrSub => {
                let tail = s.get(i(1) as usize..).unwrap_or_default();
                Value::string(if v.len() > 2 {
                    &tail[..start(2).min(tail.len())]
                } else {
                    tail
                })
            }
            B::StrTod => Real(decimal(&first.text())),
            B::StrTol => Int(integer(&first.text())),
            B::StrChr | B::StrRchr | B::StrStr | B::StrRstr => {
                let ch = [i(1) as u8];
                let sub = if matches!(b, B::StrChr | B::StrRchr) {
                    &ch[..]
                } else {
                    v[1].bytes()
                };
                let found = if matches!(b, B::StrRchr | B::StrRstr) {
                    let end = if v.len() == 3 {
                        if offset == usize::MAX {
                            return Ok(Int(-1));
                        }
                        offset.min(s.len())
                    } else {
                        s.len()
                    };
                    (0..=end).rev().find(|&i| s[i..].starts_with(sub))
                } else {
                    (offset..=s.len()).find(|&i| s[i..].starts_with(sub))
                };
                Int(found.map_or(-1, |p| p as i32))
            }
            B::StrXstr => {
                let subject = first.text();
                let re = fancy_regex::Regex::new(&v[1].text())
                    .map_err(|e| self.err(pos, e.to_string()))?;
                let m = if subject.is_char_boundary(offset) {
                    re.find_from_pos(&subject, offset)
                        .map_err(|e| self.err(pos, e.to_string()))?
                } else {
                    None
                };
                if let Some(slot) = refs.get(&3) {
                    self.write(slot, Int(m.map_or(0, |x| x.as_str().len() as i32)));
                }
                Int(m.map_or(-1, |x| x.start() as i32))
            }
            B::StrJoin => {
                let chunks: Vec<_> = array(first).iter().map(Value::bytes).collect();
                if chunks.iter().map(|x| x.len()).sum::<usize>() > 16_777_216 {
                    return Err(self.err(pos, "join too long"));
                }
                let mut joined = chunks.join(&(i(1) as u8));
                if i(1) == 10 && !chunks.is_empty() {
                    joined.push(10)
                }
                Value::string(joined)
            }
            B::StrSplit => {
                let data = v[1].bytes();
                let sep = i(2) as u8;
                let mut values: Vec<_> = data.split(|b| *b == sep).map(Value::string).collect();
                if sep == b'\n' && (data.is_empty() || data.ends_with(b"\n")) {
                    values.pop();
                }
                let count = values.len();
                self.write(&refs[&0], Array(Rc::new(values)));
                Int(count as i32)
            }
            B::Sort => self.sort(v, refs, pos)?,
            B::Lookup => {
                let sep = if v.len() == 4 { i(3) as u8 } else { b'\t' };
                let rows = array(first);
                let col = if matches!(v[2], Value::Str(_)) {
                    rows.first()
                        .and_then(|r| {
                            fields(r.bytes(), sep)
                                .iter()
                                .position(|s| s == v[2].bytes())
                        })
                        .unwrap_or(usize::MAX)
                } else {
                    i(2) as usize
                };
                let found = rows
                    .iter()
                    .map(|row| fields(row.bytes(), sep))
                    .find(|cells| v[1].bytes().is_empty() || cells[0] == v[1].bytes())
                    .and_then(|cells| cells.into_iter().nth(col))
                    .unwrap_or_default();
                Value::string(found)
            }
            B::UrnBase | B::UrnVersion => {
                let text = first.text();
                let (name, num) = text
                    .rsplit_once('/')
                    .and_then(|(p, n)| Some((p, n.parse::<i32>().ok()?)))
                    .unwrap_or((&text, -1));
                if b == B::UrnBase {
                    Value::string(name)
                } else {
                    Int(num)
                }
            }
            B::CfgGet => self
                .env
                .config
                .get(first.text().trim_start_matches("ULP:"))
                .map(Value::string)
                .or_else(|| v.get(1).cloned())
                .unwrap_or_else(|| Value::string("")),
            B::CfgSet => {
                self.env.config.insert(
                    first.text().trim_start_matches("ULP:").to_owned(),
                    v[1].text(),
                );
                Value::Void
            }
            B::Variant => Value::string(&self.env.variant),
            B::SetVariant => {
                self.env.variant = first.text();
                Int(1)
            }
            B::Language => Value::string("en"),
            B::Country => Value::string("US"),
            B::Palette => Int(crate::layers::PALETTE
                .get(x as usize)
                .copied()
                .unwrap_or_default() as i32),
            B::DlgMessageBox => {
                let labels = v[1..].iter().map(Value::text).collect::<Vec<_>>();
                let cancel = labels
                    .iter()
                    .position(|s| s.starts_with('-'))
                    .unwrap_or_else(|| labels.len().saturating_sub(1));
                let idx = self
                    .env
                    .message_box
                    .map_or(cancel, |cb| cb(&first.text(), &labels));
                if idx >= labels.len().max(1) {
                    return Err(self.err(pos, "invalid button index"));
                }
                Int(idx as i32)
            }
            B::DlgFileOpen | B::DlgFileSave | B::DlgDirectory => {
                let arg = |i| v.get(i).map(Value::text).unwrap_or_default();
                Value::string(
                    self.env
                        .choose_path
                        .map(|cb| cb(b, &arg(0), &arg(1), &arg(2)))
                        .unwrap_or_default(),
                )
            }
            B::Status => Value::Void,
            _ => return self.io(b, v, refs, pos),
        })
    }
}

fn fields(row: &[u8], sep: u8) -> Vec<Vec<u8>> {
    let mut cells = Vec::new();
    let mut field = Vec::new();
    let mut it = row.iter().copied().peekable();
    let mut quoted = false;
    while let Some(byte) = it.next() {
        if byte == b'"' {
            if quoted && it.next_if_eq(&b'"').is_some() {
                field.push(byte)
            } else {
                quoted = !quoted
            }
        } else if !quoted && byte == sep {
            cells.push(std::mem::take(&mut field))
        } else {
            field.push(byte)
        }
    }
    cells.push(field);
    cells
}
#[cfg(test)]
mod tests {
    use super::*;
    #[test]
    fn lookup_fields() {
        let result=run("table",br#"string rows[]={"Key;Value","A;\"two;three\"","B;\"a\"\"b\""};printf("%s %s %s",lookup(rows,"",1,';'),lookup(rows,"A","Value",';'),lookup(rows,"B",1,';'));"#,&mut Environment::default()).unwrap();
        assert_eq!(result.stdout, br#"Value two;three a"b"#)
    }
}
