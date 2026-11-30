use std::io::{self, Read, Write};

pub const RECORD: u8 = 1;
pub const READY: u8 = 2;
pub const EVENT: u8 = 3;
pub const MAX_PAYLOAD: usize = 512 * 1024;

#[derive(Debug, PartialEq, Eq)]
pub struct Packet {
    pub kind: u8,
    pub channel: u16,
    pub recovery: bool,
    pub payload: Vec<u8>,
}

impl Packet {
    pub fn read(mut input: impl Read) -> io::Result<Option<Self>> {
        let mut header = [0; 8];
        loop {
            match input.read(&mut header[..1]) {
                Ok(0) => return Ok(None),
                Ok(_) => break,
                Err(e) if e.kind() == io::ErrorKind::Interrupted => continue,
                Err(e) => return Err(e),
            }
        }
        input.read_exact(&mut header[1..])?;
        let length = u32::from_le_bytes(header[4..].try_into().unwrap()) as usize;
        if header[3] > 1 || length > MAX_PAYLOAD {
            return Err(io::Error::new(
                io::ErrorKind::InvalidData,
                "invalid packet envelope",
            ));
        }
        let mut payload = vec![0; length];
        input.read_exact(&mut payload)?;
        Ok(Some(Self {
            kind: header[0],
            channel: u16::from_le_bytes([header[1], header[2]]),
            recovery: header[3] == 1,
            payload,
        }))
    }

    pub fn write(&self, mut output: impl Write) -> io::Result<()> {
        if self.payload.len() > MAX_PAYLOAD {
            return Err(io::Error::new(
                io::ErrorKind::InvalidInput,
                "oversized packet",
            ));
        }
        output.write_all(&[self.kind])?;
        output.write_all(&self.channel.to_le_bytes())?;
        output.write_all(&[u8::from(self.recovery)])?;
        output.write_all(&(self.payload.len() as u32).to_le_bytes())?;
        output.write_all(&self.payload)?;
        output.flush()
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn binary_records_preserve_boundaries_and_eof() {
        let packet = Packet {
            kind: RECORD,
            channel: 513,
            recovery: true,
            payload: vec![0, 255, 1],
        };
        let mut bytes = vec![];
        packet.write(&mut bytes).unwrap();
        packet.write(&mut bytes).unwrap();
        let mut input = bytes.as_slice();
        for _ in 0..2 {
            assert_eq!(Packet::read(&mut input).unwrap().as_ref(), Some(&packet));
        }
        assert!(Packet::read(input).unwrap().is_none());
    }

    #[test]
    fn incomplete_and_oversized_records_fail_before_dispatch() {
        for bytes in [
            &[1, 0][..],
            &[1, 1, 0, 0, 5, 0, 0, 0, 1],
            &[1, 1, 0, 0, 255, 255, 255, 255],
            &[1, 1, 0, 2, 0, 0, 0, 0],
        ] {
            assert!(Packet::read(bytes).is_err());
        }
    }
}
