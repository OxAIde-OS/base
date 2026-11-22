/*
 * Copyright (c) 2010-2016 Broadcom Corporation
 * Copyright (c) 2018 Patrick Wildt <patrick@blueri.se>
 *
 * Permission to use, copy, modify, and/or distribute this software for any
 * purpose with or without fee is hereby granted, provided that the above
 * copyright notice and this permission notice appear in all copies.
 *
 * THE SOFTWARE IS PROVIDED "AS IS" AND THE AUTHOR DISCLAIMS ALL WARRANTIES
 * WITH REGARD TO THIS SOFTWARE INCLUDING ALL IMPLIED WARRANTIES OF
 * MERCHANTABILITY AND FITNESS. IN NO EVENT SHALL THE AUTHOR BE LIABLE FOR
 * ANY SPECIAL, DIRECT, INDIRECT, OR CONSEQUENTIAL DAMAGES OR ANY DAMAGES
 * WHATSOEVER RESULTING FROM LOSS OF USE, DATA OR PROFITS, WHETHER IN AN
 * ACTION OF CONTRACT, NEGLIGENCE OR OTHER TORTIOUS ACTION, ARISING OUT OF
 * OR IN CONNECTION WITH THE USE OR PERFORMANCE OF THIS SOFTWARE.
 */

//! NVRAM parsing and conversion for Broadcom FullMAC Wi-Fi chipsets.
//! Ported from OpenBSD sys/dev/ic/bwfm.c `bwfm_nvram_convert`.

/// Convert plain text NVRAM (.txt file) into the binary format expected by the
/// Broadcom firmware.
///
/// Rules:
/// - Lines starting with `#` are ignored (comments).
/// - Carriage return `\r` is stripped.
/// - Newlines `\n` are converted into NUL delimiters `\0` (empty lines skipped).
/// - The result is padded with NUL bytes up to a 4-byte boundary.
/// - A 4-byte length token is appended:
///   `token = (words & 0xffff) | ((!words & 0xffff) << 16)`
pub fn nvram_convert(input: &[u8]) -> Vec<u8> {
    let mut out = Vec::with_capacity(input.len() + 64);
    let mut line_len = 0;
    let mut skip_comment = false;

    for &b in input {
        if b == b'\n' {
            if line_len > 0 {
                out.push(b'\0');
            }
            line_len = 0;
            skip_comment = false;
            continue;
        }
        if skip_comment {
            continue;
        }
        if b == b'#' && line_len == 0 {
            skip_comment = true;
            continue;
        }
        if b == b'\r' {
            continue;
        }
        out.push(b);
        line_len += 1;
    }
    // If the file didn't end with a newline but had a line, end it with NUL
    if line_len > 0 {
        out.push(b'\0');
    }

    // Pad to 4-byte alignment
    let count = out.len();
    // OpenBSD ensures at least one NUL pad and aligns to 4:
    // pad = roundup(count + 1, 4) - count
    let extra_pad = ((count + 1 + 3) & !3) - count;
    out.resize(count + extra_pad, 0);

    let final_data_len = out.len();
    let words = (final_data_len / 4) as u32;
    let token = (words & 0xffff) | ((!words & 0xffff) << 16);
    out.extend_from_slice(&token.to_le_bytes());

    out
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn test_nvram_conversion() {
        let sample = b"# Comment line\n\
sromrev=11\r\n\
boardrev=0x1101\n\
# Another comment\n\
macaddr=b8:27:eb:11:22:33\n";

        let converted = nvram_convert(sample);
        assert!(converted.len() % 4 == 0);
        assert!(converted.len() >= 8);

        // Verify entries end with \0
        let text = &converted[..converted.len() - 4];
        let entries: Vec<&[u8]> = text.split(|&b| b == 0).filter(|s| !s.is_empty()).collect();
        assert_eq!(entries.len(), 3);
        assert_eq!(entries[0], b"sromrev=11");
        assert_eq!(entries[1], b"boardrev=0x1101");
        assert_eq!(entries[2], b"macaddr=b8:27:eb:11:22:33");

        // Verify token
        let words = (text.len() / 4) as u32;
        let expected_token = (words & 0xffff) | ((!words & 0xffff) << 16);
        let token_bytes = &converted[converted.len() - 4..];
        let token = u32::from_le_bytes(token_bytes.try_into().unwrap());
        assert_eq!(token, expected_token);
    }
}
