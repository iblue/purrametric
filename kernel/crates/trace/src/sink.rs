//! Where recordings go: the application decides, through a [`TraceSink`].

use crate::record::TraceRecord;

/// Receives the recording of every feature as soon as the feature is done, on success, failure and bug alike.
///
/// Set by the application on the part. The recording still references geometry and worlds; a sink that stores it or
/// sends it across a process boundary draws it first with [`TraceRecord::render`].
pub trait TraceSink: Send {
    /// Takes the recording of one feature.
    fn write(&mut self, record: TraceRecord);
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::counter::CounterSet;
    use crate::record::TraceLevel;

    #[derive(Default)]
    struct Collect(Vec<String>);

    impl TraceSink for Collect {
        fn write(&mut self, record: TraceRecord) {
            self.0.push(record.feature);
        }
    }

    #[test]
    fn a_sink_receives_records() {
        let mut sink = Collect::default();
        let record = TraceRecord {
            feature: "Extrude 1".to_string(),
            level: TraceLevel::Spans,
            entries: Vec::new(),
            counters: CounterSet::default(),
            aborted: false,
        };
        let sink_ref: &mut dyn TraceSink = &mut sink;
        sink_ref.write(record);
        assert_eq!(sink.0, vec!["Extrude 1"]);
    }
}
