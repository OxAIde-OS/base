//! Cryptographic primitives for WPA2-PSK (CCMP) authentication.
//!
//! Implements HMAC-SHA1, PRF-512, PBKDF2-HMAC-SHA1, and RFC 3394 AES Key Unwrap
//! using crates (`aes` 0.8.4, `sha1` 0.11.0).

use aes::cipher::{BlockDecrypt, KeyInit, generic_array::GenericArray};
use aes::Aes128;
use sha1::{Digest, Sha1};

/// Compute SHA-1 digest over `data`.
pub fn sha1_digest(data: &[u8]) -> [u8; 20] {
    let mut hasher = Sha1::new();
    hasher.update(data);
    let result = hasher.finalize();
    let mut out = [0u8; 20];
    out.copy_from_slice(&result);
    out
}

/// Compute HMAC-SHA1 (RFC 2104) over `data` using `key`.
pub fn hmac_sha1(key: &[u8], data: &[u8]) -> [u8; 20] {
    let mut k = [0u8; 64];
    if key.len() > 64 {
        let hashed = sha1_digest(key);
        k[..20].copy_from_slice(&hashed);
    } else {
        k[..key.len()].copy_from_slice(key);
    }

    let mut ipad = [0x36u8; 64];
    let mut opad = [0x5cu8; 64];
    for i in 0..64 {
        ipad[i] ^= k[i];
        opad[i] ^= k[i];
    }

    let mut inner = Sha1::new();
    inner.update(&ipad);
    inner.update(data);
    let inner_hash = inner.finalize();

    let mut outer = Sha1::new();
    outer.update(&opad);
    outer.update(&inner_hash);
    let outer_hash = outer.finalize();

    let mut out = [0u8; 20];
    out.copy_from_slice(&outer_hash);
    out
}

/// SHA-1 based Pseudo-Random Function generating 512 bits (64 bytes).
///
/// Implements IEEE 802.11-2016 clause 12.7.1.2 / IEEE 802.11i clause 8.5.1.1:
/// PRF-512(K, A, B) = HMAC-SHA1(K, A || B || 0) || HMAC-SHA1(K, A || B || 1) || ...
pub fn prf_512(key: &[u8], label: &[u8], context: &[u8]) -> [u8; 64] {
    let mut out = [0u8; 64];
    let mut offset = 0;
    let mut count = 0u8;

    while offset < 64 {
        let mut msg = Vec::with_capacity(label.len() + context.len() + 1);
        msg.extend_from_slice(label);
        msg.extend_from_slice(context);
        msg.push(count);

        let digest = hmac_sha1(key, &msg);
        let take = std::cmp::min(20, 64 - offset);
        out[offset..offset + take].copy_from_slice(&digest[..take]);
        offset += take;
        count += 1;
    }

    out
}

/// Derive Pairwise Transient Key (PTK) per IEEE 802.11-2016 clause 12.7.1.3.
///
/// Inputs:
/// - `pmk`: 32-byte Pairwise Master Key
/// - `sta_mac`: 6-byte Station MAC address (SPA)
/// - `ap_mac`: 6-byte Access Point MAC address (AA)
/// - `snonce`: 32-byte Station Nonce
/// - `anonce`: 32-byte Authenticator Nonce
///
/// Returns 64-byte PTK:
/// - bytes 0..16: KCK (Key Confirmation Key)
/// - bytes 16..32: KEK (Key Encryption Key)
/// - bytes 32..48: TK (Temporal Key for CCMP)
/// - bytes 48..64: reserved / MIC key for TKIP
pub fn derive_ptk(
    pmk: &[u8; 32],
    sta_mac: &[u8; 6],
    ap_mac: &[u8; 6],
    snonce: &[u8; 32],
    anonce: &[u8; 32],
) -> [u8; 64] {
    // Context = Min(AA, SPA) || Max(AA, SPA) || Min(ANonce, SNonce) || Max(ANonce, SNonce)
    let mut context = [0u8; 76];
    if ap_mac < sta_mac {
        context[0..6].copy_from_slice(ap_mac);
        context[6..12].copy_from_slice(sta_mac);
    } else {
        context[0..6].copy_from_slice(sta_mac);
        context[6..12].copy_from_slice(ap_mac);
    }

    if anonce < snonce {
        context[12..44].copy_from_slice(anonce);
        context[44..76].copy_from_slice(snonce);
    } else {
        context[12..44].copy_from_slice(snonce);
        context[44..76].copy_from_slice(anonce);
    }

    let label = b"Pairwise key expansion\0";
    prf_512(pmk, label, &context)
}

/// Derive PMK from passphrase and SSID using PBKDF2-HMAC-SHA1 (IEEE 802.11-2016 clause 12.7.1.3).
pub fn pbkdf2_sha1(password: &[u8], salt: &[u8], iterations: u32, out: &mut [u8]) {
    let mut block_num = 1u32;
    let mut out_pos = 0;

    while out_pos < out.len() {
        let mut salt_and_block = Vec::with_capacity(salt.len() + 4);
        salt_and_block.extend_from_slice(salt);
        salt_and_block.extend_from_slice(&block_num.to_be_bytes());

        let mut u = hmac_sha1(password, &salt_and_block);
        let mut t = u;

        for _ in 1..iterations {
            u = hmac_sha1(password, &u);
            for i in 0..20 {
                t[i] ^= u[i];
            }
        }

        let take = std::cmp::min(20, out.len() - out_pos);
        out[out_pos..out_pos + take].copy_from_slice(&t[..take]);
        out_pos += take;
        block_num += 1;
    }
}

/// Parse a 64-character hexadecimal PMK string into 32 raw bytes.
pub fn parse_hex_pmk(hex: &str) -> Option<[u8; 32]> {
    if hex.len() != 64 {
        return None;
    }
    let mut pmk = [0u8; 32];
    for i in 0..32 {
        pmk[i] = u8::from_str_radix(&hex[i * 2..i * 2 + 2], 16).ok()?;
    }
    Some(pmk)
}

/// Unwrap Key Data using AES Key Unwrap (RFC 3394 Section 2.2.2).
///
/// Inputs:
/// - `kek`: 128-bit Key Encryption Key (from PTK[16..32])
/// - `ciphertext`: Wrapped key data (minimum 24 bytes, multiple of 8 bytes)
///
/// Returns unwrapped plaintext, or an error if integrity check fails.
pub fn aes_unwrap_key(kek: &[u8; 16], ciphertext: &[u8]) -> Result<Vec<u8>, &'static str> {
    if ciphertext.len() < 24 || ciphertext.len() % 8 != 0 {
        return Err("ciphertext length must be at least 24 bytes and a multiple of 8");
    }

    let n = (ciphertext.len() / 8) - 1;
    let mut a = u64::from_be_bytes(ciphertext[0..8].try_into().unwrap());
    let mut r = Vec::with_capacity(n);
    for i in 0..n {
        let chunk = &ciphertext[(i + 1) * 8..(i + 2) * 8];
        r.push(u64::from_be_bytes(chunk.try_into().unwrap()));
    }

    let cipher = Aes128::new(GenericArray::from_slice(kek));

    for j in (0..=5).rev() {
        for i in (0..n).rev() {
            let t = (n * j + (i + 1)) as u64;
            let mut block = [0u8; 16];
            block[0..8].copy_from_slice(&(a ^ t).to_be_bytes());
            block[8..16].copy_from_slice(&r[i].to_be_bytes());

            let mut ga_block = GenericArray::clone_from_slice(&block);
            cipher.decrypt_block(&mut ga_block);

            a = u64::from_be_bytes(ga_block[0..8].try_into().unwrap());
            r[i] = u64::from_be_bytes(ga_block[8..16].try_into().unwrap());
        }
    }

    const RFC3394_IV: u64 = 0xa6a6a6a6a6a6a6a6;
    if a != RFC3394_IV {
        return Err("RFC 3394 integrity check failed");
    }

    let mut plaintext = Vec::with_capacity(n * 8);
    for val in r {
        plaintext.extend_from_slice(&val.to_be_bytes());
    }

    Ok(plaintext)
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn test_hmac_sha1_rfc2202() {
        // RFC 2202 Test 1
        let key = [0x0bu8; 20];
        let data = b"Hi There";
        let expected = [
            0xb6, 0x17, 0x31, 0x86, 0x55, 0x05, 0x72, 0x64, 0xe2, 0x8b, 0xc0, 0xb6, 0xfb, 0x37,
            0x8c, 0x8e, 0xf1, 0x46, 0xbe, 0x00,
        ];
        assert_eq!(hmac_sha1(&key, data), expected);
    }

    #[test]
    fn test_pbkdf2_sha1_rfc6070() {
        // RFC 6070: Password = "password", Salt = "salt", c = 4096, dkLen = 20
        let mut out = [0u8; 20];
        pbkdf2_sha1(b"password", b"salt", 4096, &mut out);
        let expected = [
            0x4b, 0x00, 0x79, 0x01, 0xb7, 0x65, 0x48, 0x9a, 0xbe, 0xad, 0x49, 0xd9, 0x26, 0xf7,
            0x21, 0xd0, 0x65, 0xa4, 0x29, 0xc1,
        ];
        assert_eq!(out, expected);
    }

    #[test]
    fn test_rfc3394_unwrap() {
        // RFC 3394 Section 4.1: 128-bit Key Wrap
        let kek: [u8; 16] = [
            0x00, 0x01, 0x02, 0x03, 0x04, 0x05, 0x06, 0x07, 0x08, 0x09, 0x0a, 0x0b, 0x0c, 0x0d,
            0x0e, 0x0f,
        ];
        let ciphertext: [u8; 24] = [
            0x1f, 0xa6, 0x8b, 0x0a, 0x81, 0x12, 0xb4, 0x47, 0xae, 0xf3, 0x4b, 0xd8, 0xfb, 0x5a,
            0x7b, 0x82, 0x9d, 0x3e, 0x86, 0x23, 0x71, 0xd2, 0xcf, 0xe5,
        ];
        let expected_key: [u8; 16] = [
            0x00, 0x11, 0x22, 0x33, 0x44, 0x55, 0x66, 0x77, 0x88, 0x99, 0xaa, 0xbb, 0xcc, 0xdd,
            0xee, 0xff,
        ];

        let unwrapped = aes_unwrap_key(&kek, &ciphertext).expect("unwrap failed");
        assert_eq!(unwrapped.as_slice(), &expected_key);
    }

    #[test]
    fn test_ieee80211i_ptk_derivation() {
        let aa = [0x00, 0x0b, 0x6b, 0x31, 0x6e, 0x12];
        let spa = [0x00, 0x0b, 0x6b, 0xbf, 0x86, 0xd2];
        let anonce = [
            0x52, 0x75, 0xe5, 0xd3, 0x2b, 0xe5, 0x5c, 0x06, 0x91, 0xb5, 0xc2, 0x19, 0x64, 0x2e,
            0xeb, 0x9a, 0xde, 0x16, 0x01, 0x00, 0x41, 0x2d, 0xe9, 0x41, 0xb6, 0x4a, 0x13, 0x2e,
            0xbf, 0xb5, 0x79, 0x97,
        ];
        let snonce = [
            0xcd, 0xac, 0x18, 0xfd, 0x06, 0x78, 0xdc, 0xf4, 0x5e, 0x6a, 0x88, 0xb1, 0x3d, 0x8d,
            0x85, 0xf8, 0xd0, 0x72, 0xee, 0xf0, 0xdb, 0x8e, 0x75, 0x20, 0x7e, 0xb4, 0xd3, 0x52,
            0x77, 0x57, 0x97, 0x37,
        ];
        let pmk = [
            0x0d, 0xc1, 0xc9, 0x9b, 0x0e, 0x85, 0x52, 0x80, 0xa7, 0x92, 0xab, 0x4f, 0x48, 0xde,
            0x21, 0x4e, 0x05, 0xca, 0x9f, 0x2c, 0x65, 0xc9, 0xf2, 0x99, 0x53, 0xa1, 0xf0, 0x1c,
            0x2d, 0x7d, 0x2d, 0x6f,
        ];

        let ptk = derive_ptk(&pmk, &spa, &aa, &snonce, &anonce);

        let expected_kck = [
            0xec, 0x04, 0x7c, 0x60, 0x1e, 0x91, 0x27, 0x69, 0x06, 0x5f, 0xd6, 0xc8, 0x43, 0xc3,
            0x4c, 0xfd,
        ];
        let expected_kek = [
            0x7b, 0x6b, 0x8e, 0xed, 0x61, 0x5c, 0x8c, 0x44, 0x24, 0x44, 0x31, 0x3b, 0x75, 0x95,
            0x77, 0x2f,
        ];
        let expected_tk = [
            0x08, 0x14, 0x0d, 0xea, 0xa2, 0x64, 0x94, 0xd5, 0xab, 0x51, 0xaa, 0x0c, 0x69, 0xd1,
            0x3f, 0x06,
        ];

        assert_eq!(&ptk[0..16], &expected_kck);
        assert_eq!(&ptk[16..32], &expected_kek);
        assert_eq!(&ptk[32..48], &expected_tk);
    }
}
