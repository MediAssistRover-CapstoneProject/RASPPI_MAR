"""Software-only checks for delivery custody. No camera, network or GPIO."""
import sys
import unittest
from datetime import datetime, timedelta, timezone
from pathlib import Path
from types import SimpleNamespace
from unittest.mock import Mock
from uuid import uuid4

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))
from mediassist.contracts import StepError
from mediassist.step_contract import validate_step
from mediassist.step_worker import StepWorker


class DeliverySosTests(unittest.TestCase):
    cfg = {"enabled_step_types": ["CONTROL_HARDWARE", "INTERACT"], "speech": {"enabled": True},
           "unlock_policy": "STAFF_VERIFIED", "compartments": ["CART_MAIN"]}

    def unlock(self, stage="SOS", purpose="DELIVERY_SOS", seconds=30):
        expires = datetime.now(timezone.utc) + timedelta(seconds=seconds)
        grant = {"mode": "STAFF_VERIFIED", "purpose": purpose, "valid_until": expires.isoformat(),
                 "verification_id": str(uuid4()), "actor_account_id": str(uuid4())}
        return {"stepCode": "UNLOCK_" + stage, "stepType": "CONTROL_HARDWARE", "timeoutSec": 15,
                "params": {"action": "UNLOCK_COMPARTMENT", "compartment_id": "CART_MAIN", "authorization": grant}}

    def test_delivery_grants(self):
        for stage in ("SENDER", "RECEIVER", "SOS"):
            with self.subTest(stage=stage):
                validate_step(self.unlock(stage, "DELIVERY_" + stage), self.cfg, {})

    def test_cannot_swap_receiver_and_sos_grants(self):
        for command in (self.unlock("RECEIVER"), self.unlock(purpose="DELIVERY_RECEIVER")):
            with self.assertRaises(StepError) as caught:
                validate_step(command, self.cfg, {})
            self.assertEqual(caught.exception.code, "STAFF_VERIFICATION_PURPOSE_MISMATCH")

    def test_reject_missing_expired_and_unknown_grants(self):
        missing = self.unlock()
        del missing["params"]["authorization"]
        for command, code in [(missing, "STAFF_VERIFICATION_REQUIRED"),
                              (self.unlock(seconds=-5), "STAFF_VERIFICATION_EXPIRED"),
                              (self.unlock(purpose="OTHER"), "INVALID_COMMAND")]:
            with self.assertRaises(StepError) as caught:
                validate_step(command, self.cfg, {})
            self.assertEqual(caught.exception.code, code)

    def test_sos_speech(self):
        validate_step({"stepCode": "SPEAK_ARRIVAL_SOS", "stepType": "INTERACT", "timeoutSec": 12,
                       "params": {"action": "SPEAK", "prompt_key": "DELIVERY_AT_SOS",
                                  "data": {"text": "Mời nhân viên trực nhận hàng.", "language_code": "vi"}}},
                      self.cfg, {})

    def test_capability_requires_ready_scanner_even_if_hardware_lists_it(self):
        cap = "delivery-sos-handover-v1"
        worker = StepWorker(self.cfg, {"capabilities": [cap]}, Mock(), SimpleNamespace())
        self.assertNotIn(cap, worker.advertised_capabilities())
        worker.staff_qr = Mock()
        self.assertTrue({cap, "staff-qr-scan-v1", "secure-unlock-v1"} <= set(worker.advertised_capabilities()))
