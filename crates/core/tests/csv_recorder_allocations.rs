//! A `CsvRecorder`'s `record` allocates nothing on the recording thread
//! (APE-400), hand-offs of full chunks to the writer included: the empty
//! chunks come from the pool, and the written ones go back to it.
//!
//! A test binary of its own, so the counting allocator is its global one;
//! the counts are the test thread's alone.

use apex_core::telemetry::{CHUNK_ROWS, Channel, CsvRecorder, Recorder};
use apex_platform::alloc_count::{self, CountingAlloc};
use std::thread;
use std::time::Duration;

#[global_allocator]
static ALLOC: CountingAlloc = CountingAlloc;

#[test]
fn recording_allocates_nothing_across_hand_offs() {
    assert!(alloc_count::installed());
    let channels: Vec<Channel> = (0..97).map(|i| Channel::new(format!("ch{i}"), "-")).collect();
    let mut rec = CsvRecorder::start(channels.clone(), Vec::new()).unwrap();
    let mut copy = Recorder::new(channels);
    let mut row = vec![0.0; 97];
    let mut allocations = 0;
    // Four chunks, two at a time: the pool holds two, and the writer
    // (polling every 100 ms) fills it again in between.
    for half in 0..2 {
        thread::sleep(Duration::from_millis(500));
        for i in half * 2 * CHUNK_ROWS..(half + 1) * 2 * CHUNK_ROWS {
            row[0] = i as f64;
            row[96] = -(i as f64) * 0.25;
            let before = alloc_count::this_thread().count;
            rec.record(&row);
            allocations += alloc_count::this_thread().count - before;
            copy.record(&row);
        }
    }
    assert_eq!(rec.pool_misses(), 0, "the writer kept the pool filled");
    assert_eq!(allocations, 0, "record allocated");
    let mut expected = Vec::new();
    copy.write_csv(&mut expected).unwrap();
    assert!(rec.finish().unwrap() == expected, "the CSV's bytes changed");
}
