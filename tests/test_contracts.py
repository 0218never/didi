import unittest
from drone_swarm_sim.contracts import EventRecord, canonical_equal, canonical_json, validate_monotonic_sequence


class ContractTests(unittest.TestCase):
  def test_event_roundtrip_and_stable_json(self):
    event = EventRecord(2, 4, "dispatch", {"b": 1, "a": [2]}, "engine")
    self.assertEqual(EventRecord.from_dict(event.to_dict()), event)
    self.assertEqual(canonical_json({"b": 1, "a": 2}), '{"a":2,"b":1}')
    self.assertTrue(canonical_equal(event.to_dict(), EventRecord.from_dict(event.to_dict()).to_dict()))


  def test_sequence_validation(self):
    validate_monotonic_sequence([EventRecord(0, 0, "a", {}), EventRecord(1, 0, "b", {})])
    with self.assertRaises(ValueError):
        validate_monotonic_sequence([EventRecord(1, 0, "a", {}), EventRecord(1, 1, "b", {})])


  def test_malformed_records_rejected(self):
    malformed = [{}, {"version": 1}, {"version": 2, "seq": 0, "tick": 0, "type": "x", "payload": {}}, {"version": 1, "seq": 0, "tick": 0, "type": "x", "payload": []}]
    for value in malformed:
        with self.subTest(value=value), self.assertRaises((ValueError, TypeError)):
            EventRecord.from_dict(value)


if __name__ == "__main__":
    unittest.main()
