use super::*;
use Value::{Array, Int};
use chrono::{Datelike, Local, Timelike, Utc};

fn stamp(timestamp: i32, pattern: &str) -> String {
    let utc = chrono::DateTime::from_timestamp(timestamp as i64, 0).unwrap();
    let (dt, mut tail) = if let Some(rest) = pattern.strip_prefix('U') {
        (utc.naive_utc(), rest)
    } else {
        (utc.with_timezone(&Local).naive_local(), pattern)
    };
    let short = tail.contains("AP") || tail.contains("ap");
    let mut quoted = false;
    let mut out = String::new();
    while !tail.is_empty() {
        if tail.starts_with("''") {
            out.push('\'');
            tail = &tail[2..];
            continue;
        }
        if tail.starts_with('\'') {
            quoted = !quoted;
            tail = &tail[1..];
            continue;
        }
        if !quoted
            && let Some((token, fmt)) = [
                ("yyyy", "%Y"),
                ("yy", "%y"),
                ("MMMM", "%B"),
                ("MMM", "%b"),
                ("MM", "%m"),
                ("M", "%-m"),
                ("dddd", "%A"),
                ("ddd", "%a"),
                ("dd", "%d"),
                ("d", "%-d"),
                ("HH", "%H"),
                ("H", "%-H"),
                ("hh", if short { "%I" } else { "%H" }),
                ("h", if short { "%-I" } else { "%-H" }),
                ("mm", "%M"),
                ("m", "%-M"),
                ("ss", "%S"),
                ("s", "%-S"),
                ("zzz", "000"),
                ("z", "0"),
                ("AP", "%p"),
                ("ap", "%P"),
            ]
            .into_iter()
            .find(|(k, _)| tail.starts_with(k))
        {
            out.push_str(&dt.format(fmt).to_string());
            tail = &tail[token.len()..];
            continue;
        }
        let c = tail.chars().next().unwrap();
        out.push(c);
        tail = &tail[c.len_utf8()..]
    }
    out
}
fn glob(pat: &str, name: &str) -> bool {
    let (pat, name) = (pat.as_bytes(), name.as_bytes());
    let (mut p, mut n, mut star, mut resume) = (0, 0, None, 0);
    while n < name.len() {
        if pat.get(p) == Some(&b'*') {
            p += 1;
            star = Some(p);
            resume = n
        } else if pat
            .get(p)
            .is_some_and(|b| *b == b'?' || b.eq_ignore_ascii_case(&name[n]))
        {
            p += 1;
            n += 1
        } else if let Some(i) = star {
            resume += 1;
            n = resume;
            p = i
        } else {
            return false;
        }
    }
    pat[p..].iter().all(|c| *c == b'*')
}
fn path_parts(s: &str) -> (&str, &str) {
    s.split_at(s.rfind(['/', '\\']).map_or(0, |i| i + 1))
}
impl Vm<'_> {
    fn xml(&mut self, b: B, v: &[Value], refs: &BTreeMap<usize, Slot>, pos: Pos) -> Result<Value> {
        let multi = matches!(b, B::XmlAttributes | B::XmlElements | B::XmlTags);
        let index = usize::from(multi);
        let data = v[index].text();
        let doc = roxmltree::Document::parse(&data).map_err(|e| self.err(pos, e.to_string()))?;
        let path = v[index + 1].text();
        let mut nodes = vec![doc.root()];
        for key in path.split('/').filter(|s| !s.is_empty()) {
            nodes = nodes
                .iter()
                .flat_map(|n| n.children())
                .filter(|n| n.is_element() && (key == "*" || n.tag_name().name() == key))
                .collect()
        }
        let mut result = Vec::new();
        for n in nodes {
            match b {
                B::XmlAttributes => result.extend(n.attributes().map(|a| Value::string(a.name()))),
                B::XmlTags => result.extend(
                    n.children()
                        .filter(|n| n.is_element())
                        .map(|e| Value::string(e.tag_name().name())),
                ),
                B::XmlAttribute => {
                    return Ok(Value::string(
                        n.attribute(v[2].text().as_str()).unwrap_or_default(),
                    ));
                }
                B::XmlText => {
                    return Ok(Value::string(
                        n.descendants()
                            .filter(|e| e.is_text())
                            .filter_map(|e| e.text())
                            .collect::<String>(),
                    ));
                }
                _ => result.push(Value::string(&data[n.range()])),
            }
        }
        if !multi {
            return Ok(result
                .into_iter()
                .next()
                .unwrap_or_else(|| Value::string("")));
        }
        if matches!(b, B::XmlAttributes | B::XmlTags) {
            let mut seen = std::collections::BTreeSet::new();
            result.retain(|item| seen.insert(item.bytes().to_vec()));
        }
        let count = result.len();
        self.write(&refs[&0], Array(Rc::new(result)));
        Ok(Int(count as i32))
    }
    pub(super) fn io(
        &mut self,
        b: B,
        v: &[Value],
        refs: &BTreeMap<usize, Slot>,
        pos: Pos,
    ) -> Result<Value> {
        let path = v.first().map(Value::text).unwrap_or_default();
        let (dir, name) = path_parts(&path);
        let stem = name.rfind('.').unwrap_or(name.len());
        Ok(match b {
            B::Time => Int(Utc::now().timestamp() as i32),
            B::TimeMs => Int((self.start.elapsed().as_millis() % 86400000) as i32),
            B::T2String => Value::string(stamp(
                v[0].int(),
                &v.get(1)
                    .map(Value::text)
                    .unwrap_or_else(|| "yyyy-MM-dd HH:mm:ss".into()),
            )),
            B::T2Day
            | B::T2DayOfWeek
            | B::T2Hour
            | B::T2Minute
            | B::T2Month
            | B::T2Second
            | B::T2Year => {
                let dt = chrono::DateTime::from_timestamp(v[0].int() as i64, 0)
                    .unwrap()
                    .with_timezone(&Local);
                Int(match b {
                    B::T2Day => dt.day(),
                    B::T2DayOfWeek => dt.weekday().num_days_from_sunday(),
                    B::T2Hour => dt.hour(),
                    B::T2Minute => dt.minute(),
                    B::T2Month => dt.month0(),
                    B::T2Second => dt.second(),
                    _ => dt.year() as u32,
                } as i32)
            }
            B::FileName => Value::string(name),
            B::FileDir => Value::string(dir),
            B::FileExt => Value::string(&name[stem..]),
            B::FileSetExt => {
                let ext = v[1].text();
                let dot = if ext.is_empty() || ext.starts_with('.') {
                    ""
                } else {
                    "."
                };
                Value::string(format!("{dir}{}{dot}{ext}", &name[..stem]))
            }
            B::FileError => Int(std::mem::take(&mut self.file_error) as i32),
            B::FileSize | B::FileTime => {
                let data = self
                    .out
                    .files
                    .get(&path)
                    .or_else(|| self.env.files.get(&path));
                self.file_error |= data.is_none();
                if b == B::FileSize {
                    Int(data.map_or(-1, |a| a.len() as i32))
                } else {
                    Int(self.env.modified.get(&path).copied().unwrap_or_default())
                }
            }
            B::FileRead => {
                let file = v[1].text();
                let Some(data) = self
                    .out
                    .files
                    .get(&file)
                    .or_else(|| self.env.files.get(&file))
                else {
                    self.file_error = true;
                    return Ok(Int(-1));
                };

                let dest = &refs[&0];
                let (value, count) = if !dest.ty.array {
                    (Value::string(data), data.len())
                } else {
                    let values: Vec<_> = if dest.ty.base == Base::Str {
                        data.split_inclusive(|b| *b == b'\n')
                            .map(|line| {
                                let l = line.strip_suffix(b"\n").unwrap_or(line);
                                Value::string(l.strip_suffix(b"\r").unwrap_or(l))
                            })
                            .collect()
                    } else {
                        data.iter().map(|c| Int(*c as i32)).collect()
                    };
                    let n = values.len();
                    (Array(Rc::new(values)), n)
                };
                self.write(dest, value);
                Int(count as i32)
            }
            B::FileGlob => {
                let query = v[1].text();
                let (folder, pattern) = path_parts(&query);
                let matches: std::collections::BTreeSet<_> = self
                    .env
                    .files
                    .keys()
                    .chain(self.out.files.keys())
                    .filter(|p| {
                        let (d, n) = path_parts(p);
                        folder.eq_ignore_ascii_case(d) && (pattern.is_empty() || glob(pattern, n))
                    })
                    .collect();
                let count = matches.len();
                let data = matches.into_iter().map(Value::string).collect();
                self.write(&refs[&0], Array(Rc::new(data)));
                Int(count as i32)
            }
            B::XmlAttributes
            | B::XmlAttribute
            | B::XmlElement
            | B::XmlElements
            | B::XmlTags
            | B::XmlText => return self.xml(b, v, refs, pos),
            _ => return Err(self.err(pos, format!("unsupported builtin {}", b.name()))),
        })
    }
}
