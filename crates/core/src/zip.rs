//! Just enough of the ZIP format to read the files that are made of XML.

use std::collections::HashMap;

struct Entry {
    method: u16,
    packed: usize,
    size: usize,
    offset: usize,
}

pub struct Archive<'a> {
    data: &'a [u8],
    /// By the path in lower case, because this is how they are compared in the formats based on this one.
    entries: HashMap<String, Entry>,
}

fn number(data: &[u8], at: usize, size: usize) -> Option<usize> {
    let bytes = data.get(at..at.checked_add(size)?)?;
    usize::try_from(bytes.iter().rev().fold(0_u64, |n, &b| n << 8 | b as u64)).ok()
}

fn normalize(path: &str) -> String {
    path.trim_start_matches('/').to_lowercase()
}

impl<'a> Archive<'a> {
    pub fn is_archive(data: &[u8]) -> bool {
        data.starts_with(b"PK\x03\x04")
    }

    pub fn open(data: &'a [u8]) -> Result<Self, String> {
        let entries = Self::read_entries(data).ok_or("the file is damaged or its end is missing")?;
        Ok(Self { data, entries })
    }

    /// The list of the files is at the end.
    fn read_entries(data: &[u8]) -> Option<HashMap<String, Entry>> {
        let end = memchr::memmem::rfind(data, b"PK\x05\x06")?;
        let (mut count, mut at) = (number(data, end + 10, 2)?, number(data, end + 16, 4)?);
        if count == 0xFFFF || at == 0xFFFF_FFFF {
            // The large numbers are in another structure, whose place is in one more structure before this one.
            let extended = number(data, end.checked_sub(20)? + 8, 8)?;
            (count, at) = (number(data, extended + 32, 8)?, number(data, extended + 48, 8)?);
        }
        let mut entries = HashMap::new();
        for _ in 0..count {
            if !data.get(at..)?.starts_with(b"PK\x01\x02") {
                return None;
            }
            let [name, extra, comment] =
                [number(data, at + 28, 2)?, number(data, at + 30, 2)?, number(data, at + 32, 2)?];
            // The size, the packed size, and the offset are in the same order in the extended information.
            let mut numbers =
                [number(data, at + 24, 4)?, number(data, at + 20, 4)?, number(data, at + 42, 4)?];
            let mut field = at + 46 + name;
            let next = field + extra + comment;
            while field + 4 <= next - comment {
                let size = number(data, field + 2, 2)?;
                if number(data, field, 2)? == 1 {
                    let large = numbers.iter_mut().filter(|n| **n == 0xFFFF_FFFF);
                    for (k, n) in large.enumerate() {
                        *n = number(data, field + 4 + k * 8, 8)?;
                    }
                }
                field += 4 + size;
            }
            let path = String::from_utf8_lossy(data.get(at + 46..at + 46 + name)?);
            let [size, packed, offset] = numbers;
            entries.insert(
                normalize(&path),
                Entry { method: number(data, at + 10, 2)? as u16, packed, size, offset },
            );
            at = next;
        }
        Some(entries)
    }

    /// Nothing if there is no such file.
    pub fn read(&self, path: &str) -> Result<Option<Vec<u8>>, String> {
        let Some(entry) = self.entries.get(&normalize(path)) else { return Ok(None) };
        let packed = || {
            // The lengths of the name and the extra information may be different here.
            let start = entry.offset + 30 + number(self.data, entry.offset + 26, 2)?;
            let start = start + number(self.data, entry.offset + 28, 2)?;
            self.data.get(start..start.checked_add(entry.packed)?)
        };
        let packed = packed().ok_or("a part of the file is missing")?;
        match entry.method {
            0 => Ok(Some(packed.to_vec())),
            8 => miniz_oxide::inflate::decompress_to_vec_with_limit(packed, entry.size)
                .map(Some)
                .map_err(|_| "the file is damaged".into()),
            _ => Err("the compression method is not supported".into()),
        }
    }
}
