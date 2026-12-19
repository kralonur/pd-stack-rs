//! Check wire invariants on arbitrary frames and chunk round trips on arbitrary data blocks.
#![no_main]

use libfuzzer_sys::fuzz_target;
use pd_message::extended::{Assembler, ChunkProgress, EXTENDED_HEADER_LEN, chunk_count};
use pd_message::message::{encode_chunk, encode_control, encode_data};
use pd_message::{
    Body, HEADER_LEN, Header, MAX_EXTENDED_MSG_CHUNK_LEN, MAX_EXTENDED_MSG_LEN, MAX_FRAME_LEN,
    Message,
};

fuzz_target!(|bytes: &[u8]| {
    let mut out = [0; MAX_FRAME_LEN];
    if let Ok(msg) = Message::parse(bytes) {
        let header = msg.header;
        match msg.body {
            Body::Control => {
                let len = encode_control(header, &mut out).unwrap();
                assert_eq!(&out[..len], bytes);
            }
            Body::Data(objects) => {
                let len = encode_data(header, objects.as_slice(), &mut out).unwrap();
                assert_eq!(&out[..len], bytes);
            }
            Body::Extended {
                header: ext,
                payload,
            } => {
                // Reserved bits and chunk padding need not survive re-encoding.
                let size = ext.data_size();
                assert!(size <= MAX_EXTENDED_MSG_LEN);
                if !ext.chunked() {
                    assert!(!ext.request_chunk() && ext.chunk_number() == 0);
                    assert_eq!(bytes.len(), HEADER_LEN + EXTENDED_HEADER_LEN + size);
                    assert_eq!(payload.len(), size);
                } else if ext.request_chunk() {
                    assert!(payload.is_empty() && size == 0);
                } else {
                    let start = usize::from(ext.chunk_number()) * MAX_EXTENDED_MSG_CHUNK_LEN;
                    assert!(start == 0 || start < size);
                    assert_eq!(
                        payload.len(),
                        (size - start).min(MAX_EXTENDED_MSG_CHUNK_LEN)
                    );
                }
            }
        }
    }

    if bytes.len() <= MAX_EXTENDED_MSG_LEN {
        // Table 6.2: an Extended frame. The assembler is independent of its type.
        let header = Header(1 << 15);
        let mut rx = Assembler::new();
        for n in 0..chunk_count(bytes.len()) as u8 {
            let len = encode_chunk(header, n, bytes, &mut out).unwrap();
            let frame = Message::parse(&out[..len]).unwrap();
            let Body::Extended { header, payload } = frame.body else {
                unreachable!()
            };
            let progress = rx.push(frame.header.type_bits(), header, payload).unwrap();
            assert_eq!(
                progress == ChunkProgress::Complete,
                rx.data().len() == bytes.len()
            );
        }
        assert_eq!(rx.data(), bytes);
    }
});
