pub mod v2 {
    include!(concat!(env!("OUT_DIR"), "/pcv.v2.rs"));
}

use std::io::{self, Read, Write};
use prost::Message;

pub const NATS_STREAM_META: &str = "RIG_META";
pub const NATS_STREAM_RAW: &str = "RIG_RAW";
pub const NATS_STREAM_PLACED: &str = "RIG_PLACED";
pub const NATS_STREAM_CAM: &str = "RIG_CAM";
pub const CAM_SUBJECT_WILDCARD: &str = "rig.*.cam.*";

/// Subject for one camera's frames. `cam_id` must be a single NATS token (no `.`, `*`, `>` or space).
pub fn cam_subject(capture_id: &str, cam_id: &str) -> String {
    format!("rig.{capture_id}.cam.{cam_id}")
}

pub fn cam_msg_id(capture_id: &str, cam_id: &str, stream: i32, frame_seq: u64) -> String {
    format!("{capture_id}:cam:{cam_id}:{stream}:{frame_seq}")
}

pub fn meta_subject(capture_id: &str) -> String {
    format!("rig.{capture_id}.meta")
}

pub fn batch_subject(capture_id: &str) -> String {
    format!("rig.{capture_id}.batch")
}

pub fn placed_subject(capture_id: &str, map_run_id: &str) -> String {
    format!("rig.{capture_id}.map.{map_run_id}.placed")
}

pub fn map_meta_subject(capture_id: &str, map_run_id: &str) -> String {
    format!("rig.{capture_id}.map.{map_run_id}.meta")
}

pub fn mapped_subject(capture_id: &str) -> String {
    format!("rig.{capture_id}.mapped")
}

pub fn batch_msg_id(capture_id: &str, batch_seq: u64) -> String {
    format!("{capture_id}:batch:{batch_seq}")
}

pub fn placed_msg_id(capture_id: &str, map_run_id: &str, spin_seq: u64) -> String {
    format!("{capture_id}:{map_run_id}:placed:{spin_seq}")
}

pub fn map_meta_msg_id(capture_id: &str, map_run_id: &str, kind: &str) -> String {
    format!("{capture_id}:{map_run_id}:meta:{kind}")
}

pub fn mapped_msg_id(capture_id: &str) -> String {
    format!("{capture_id}:mapped")
}

pub fn meta_msg_id(capture_id: &str, kind: &str) -> String {
    format!("{capture_id}:meta:{kind}")
}

/// Write a single protobuf message preceded by its u32 little-endian byte length.
pub fn write_length_delimited<M: Message, W: Write>(writer: &mut W, msg: &M) -> io::Result<usize> {
    let mut buf = Vec::with_capacity(msg.encoded_len());
    msg.encode(&mut buf)
        .map_err(|e| io::Error::new(io::ErrorKind::InvalidData, e))?;
    write_raw_frame(writer, &buf)
}

/// Write already-encoded bytes preceded by a u32 little-endian length prefix.
pub fn write_raw_frame<W: Write>(writer: &mut W, payload: &[u8]) -> io::Result<usize> {
    let len: u32 = payload
        .len()
        .try_into()
        .map_err(|_| io::Error::new(io::ErrorKind::InvalidData, "frame exceeds u32::MAX"))?;
    writer.write_all(&len.to_le_bytes())?;
    writer.write_all(payload)?;
    Ok(4 + payload.len())
}

/// Read the next raw length-delimited frame. Returns Ok(None) on clean EOF.
/// Returns Err(UnexpectedEof) on a torn tail so callers can detect crash truncation.
pub fn read_raw_frame<R: Read>(reader: &mut R) -> io::Result<Option<Vec<u8>>> {
    let mut len_buf = [0u8; 4];
    let mut read = 0;
    while read < 4 {
        match reader.read(&mut len_buf[read..])? {
            0 if read == 0 => return Ok(None),
            0 => {
                return Err(io::Error::new(
                    io::ErrorKind::UnexpectedEof,
                    "truncated length prefix in pbseq stream",
                ));
            }
            n => read += n,
        }
    }
    let len = u32::from_le_bytes(len_buf) as usize;
    let mut payload = vec![0u8; len];
    reader.read_exact(&mut payload)?;
    Ok(Some(payload))
}

/// Read and decode the next length-delimited protobuf message.
pub fn read_length_delimited<M: Message + Default, R: Read>(
    reader: &mut R,
) -> io::Result<Option<M>> {
    match read_raw_frame(reader)? {
        None => Ok(None),
        Some(bytes) => M::decode(bytes.as_slice())
            .map(Some)
            .map_err(|e| io::Error::new(io::ErrorKind::InvalidData, e)),
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use bytes::Bytes;
    use std::io::Cursor;

    #[test]
    fn round_trip_pbseq_archive() {
        let meta = v2::ArchiveRecord {
            record: Some(v2::archive_record::Record::Meta(v2::CaptureMeta {
                capture_id: "walk-test-001".into(),
                event: Some(v2::capture_meta::Event::Start(v2::CaptureStart {
                    wall_start_us: 1_700_000_000_000_000,
                    rig_id: "3040tc-1".into(),
                    calibration_profile: "plain".into(),
                    extrinsics_json: Bytes::from_static(b"{}"),
                })),
            })),
        };
        let batch = v2::ArchiveRecord {
            record: Some(v2::archive_record::Record::Batch(v2::RawBatch {
                capture_id: "walk-test-001".into(),
                batch_seq: 0,
                wall_start_us: 123_456,
                frames: vec![
                    v2::RawFrame {
                        source: v2::SensorSource::LidarA as i32,
                        rx_offset_us: 10,
                        payload: Bytes::from(vec![0xAA; 1206]),
                    },
                    v2::RawFrame {
                        source: v2::SensorSource::Imu as i32,
                        rx_offset_us: 25,
                        payload: Bytes::from(vec![0x01; 20]),
                    },
                ],
            })),
        };

        let mut buf = Vec::new();
        write_length_delimited(&mut buf, &meta).unwrap();
        write_length_delimited(&mut buf, &batch).unwrap();

        let mut cur = Cursor::new(buf);
        let r1: v2::ArchiveRecord = read_length_delimited(&mut cur).unwrap().unwrap();
        let r2: v2::ArchiveRecord = read_length_delimited(&mut cur).unwrap().unwrap();
        let r3: Option<v2::ArchiveRecord> = read_length_delimited(&mut cur).unwrap();

        assert_eq!(r1, meta);
        assert_eq!(r2, batch);
        assert!(r3.is_none());
    }
}
