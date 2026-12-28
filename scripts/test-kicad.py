"""The exception follows specific findings, never a warning budget."""

import unittest
from kicad_check import validate

BASELINE = {"text_height": {"issue": 69, "items": ["first"]}}


def finding(item="first", severity="warning", kind="text_height"):
    return {"type": kind, "severity": severity, "items": [{"uuid": item}]}


class WarningPolicy(unittest.TestCase):
    def check_reports(self, *rows, release=False, parity=None, disconnected=None, erc=None):
        drc = {"violations": rows, "unconnected_items": disconnected or [],
               "schematic_parity": parity or []}
        schematic = {"sheets": [{"violations": []}, {"violations": erc or []}]}
        return validate(drc, schematic, BASELINE, release)

    def test_development_accepts_only_the_recorded_instance(self):
        self.check_reports(finding())
        self.check_reports()
        for row in (finding("replacement"), finding(severity="error"), finding(kind="new")):
            with self.assertRaises(ValueError):
                self.check_reports(row)
        with self.assertRaises(ValueError):
            self.check_reports(finding(), finding())

    def test_board_connectivity_and_nested_sheets(self):
        for group in ("parity", "disconnected", "erc"):
            with self.assertRaises(ValueError):
                self.check_reports(**{group: [finding(severity="error")]})

    def test_release_does_not_inherit_exception(self):
        self.check_reports(release=True)
        with self.assertRaises(ValueError):
            self.check_reports(finding(), release=True)


if __name__ == "__main__":
    unittest.main()
