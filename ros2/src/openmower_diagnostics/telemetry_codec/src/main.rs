//! Network-free framing around the upstream RFC 9458 and RFC 9292 implementations.
use bhttp::{Message, Mode, StatusCode};
use ohttp::hpke::{Aead, Kdf, Kem};
use ohttp::{ClientRequest, KeyConfig, Server, SymmetricSuite};
use std::io::{self, Cursor, Read, Write};
use std::{env, fs, process};

type Result<T> = std::result::Result<T, Box<dyn std::error::Error>>;

/// Padded size in bytes of a full binary HTTP request.
const PAD_SIZE: usize = 512 * 1024;
/// Maximum framed payload in bytes, including room for encapsulation.
const MAX_FRAME: usize = PAD_SIZE + 4096;

/// Inner request format for a full report or a DAP contribution.
enum Request {
    Full,
    Dap,
}

impl Request {
    /// Select the HTTP method required by the receiving endpoint.
    fn method(&self) -> &[u8] {
        match self {
            Self::Full => b"POST",
            Self::Dap => b"PUT",
        }
    }

    /// Return the content type for the inner request body.
    fn media_type(&self) -> &[u8] {
        match self {
            Self::Full => b"application/json",
            Self::Dap => b"application/dap-report",
        }
    }

    /// Return the fixed plaintext length in bytes for this request kind.
    fn pad_size(&self) -> usize {
        match self {
            Self::Full => PAD_SIZE,
            Self::Dap => 8192,
        }
    }
}

/// Read a bounded payload after its four-byte big-endian length.
fn read_frame() -> Result<Vec<u8>> {
    let mut size = [0; 4];
    let mut input = io::stdin().lock();
    input.read_exact(&mut size)?;
    let len = u32::from_be_bytes(size) as usize;
    if len > MAX_FRAME {
        return Err("message too large".into());
    }
    let mut body = vec![0; len];
    input.read_exact(&mut body)?;
    Ok(body)
}

/// Prefix the payload with its byte count and flush it to the caller.
fn write_frame(data: &[u8]) -> Result<()> {
    let mut output = io::stdout().lock();
    output.write_all(&u32::try_from(data.len())?.to_be_bytes())?;
    output.write_all(data)?;
    output.flush()?;
    Ok(())
}

/// Encapsulate one padded request and return the decoded response status.
fn client(key: &str, host: &str, path: &str, kind: Request) -> Result<()> {
    let mut request = Message::request(
        kind.method().to_vec(),
        b"https".to_vec(),
        host.as_bytes().to_vec(),
        path.as_bytes().to_vec(),
    );
    request.put_header(b"content-type".to_vec(), kind.media_type().to_vec());
    request.write_content(read_frame()?);
    let mut plaintext = Vec::new();
    request.write_bhttp(Mode::KnownLength, &mut plaintext)?;
    if plaintext.len() > kind.pad_size() {
        return Err("report too large".into());
    }
    plaintext.resize(kind.pad_size(), 0);
    let client = ClientRequest::from_encoded_config_list(&hex::decode(key)?)?;
    let (ciphertext, response) = client.encapsulate(&plaintext)?;
    write_frame(&ciphertext)?;
    let decoded = response.decapsulate(&read_frame()?)?;
    let status = Message::read_bhttp(&mut Cursor::new(decoded))?
        .control()
        .status()
        .ok_or("missing response status")?;
    write_frame(&status.code().to_be_bytes())
}

/// Derive the receiver configuration from a 32-byte seed file.
fn config(path: &str) -> Result<KeyConfig> {
    let seed = fs::read(path)?;
    if seed.len() != 32 {
        return Err("receiver key seed must be exactly 32 bytes".into());
    }
    Ok(KeyConfig::derive(
        1,
        Kem::X25519Sha256,
        vec![SymmetricSuite::new(Kdf::HkdfSha256, Aead::Aes128Gcm)],
        &seed,
    )?)
}

/// Validate the inner request and wrap the caller's status in a padded response.
fn server(seed: &str, host: &str, path: &str, kind: Request) -> Result<()> {
    let gateway = Server::new(config(seed)?)?;
    let ciphertext = read_frame()?;
    let (plaintext, response) = gateway.decapsulate(&ciphertext)?;
    if plaintext.len() != kind.pad_size() {
        return Err("invalid padding".into());
    }
    let message = Message::read_bhttp(&mut Cursor::new(plaintext))?;
    let control = message.control();
    if control.method() != Some(kind.method()) || control.scheme() != Some(b"https") ||
        control.authority() != Some(host.as_bytes()) || control.path() != Some(path.as_bytes()) ||
        message.header().len() != 1 || message.header().get(b"content-type") != Some(kind.media_type()) ||
        !message.trailer().is_empty()
    {
        return Err("invalid report request".into());
    }
    write_frame(message.content())?;
    let status_bytes: [u8; 2] = read_frame()?.try_into().map_err(|_| "invalid status")?;
    let status = StatusCode::try_from(u16::from_be_bytes(status_bytes))?;
    let mut output = Vec::new();
    Message::response(status).write_bhttp(Mode::KnownLength, &mut output)?;
    output.resize(64, 0);
    write_frame(&response.encapsulate(&output)?)
}

/// Select the framing role and report format or print the public key configuration.
fn run() -> Result<()> {
    ohttp::init();
    let args: Vec<_> = env::args().skip(1).collect();
    match args.as_slice() {
        [operation, key, host, path] if operation == "client" => client(key, host, path, Request::Full),
        [operation, key, host, path] if operation == "dap-client" => client(key, host, path, Request::Dap),
        [operation, seed, host, path] if operation == "server" => server(seed, host, path, Request::Full),
        [operation, seed, host, path] if operation == "dap-server" => server(seed, host, path, Request::Dap),
        [operation, seed] if operation == "key" => {
            println!("{}", hex::encode(KeyConfig::encode_list(&[&config(seed)?])?));
            Ok(())
        }
        _ => Err("invalid codec arguments".into()),
    }
}

/// Return a failure status without logging request or response data.
fn main() {
    // The encoder/decoder has no service access, logs, or plaintext network path.
    if run().is_err() {
        process::exit(2);
    }
}
