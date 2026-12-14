"""Durable command receipt and outbox; interrupted actions never replay."""
import json
import sqlite3
import uuid
from .contracts import canonical, digest, StepError
from .store import utcnow

TERMINAL = {"SUCCEEDED", "FAILED", "TIMED_OUT", "CANCELLED", "RECOVERY_REQUIRED"}

class StepStore:
    def __init__(self, path, robot_id):
        self.db = sqlite3.connect(path)
        self.db.execute("PRAGMA journal_mode=WAL")
        self.db.execute("PRAGMA synchronous=FULL")
        self.db.executescript("""
          CREATE TABLE IF NOT EXISTS worker_identity(robot_id TEXT PRIMARY KEY);
          CREATE TABLE IF NOT EXISTS cancelled_operations(
            job_id TEXT NOT NULL, step_id TEXT NOT NULL, requested_at TEXT NOT NULL,
            PRIMARY KEY(job_id,step_id));
          CREATE TABLE IF NOT EXISTS worker_steps(
            operation TEXT PRIMARY KEY, step_id TEXT UNIQUE NOT NULL,
            job_id TEXT NOT NULL, hash TEXT NOT NULL, body TEXT NOT NULL,
            status TEXT NOT NULL, result TEXT);
          CREATE TABLE IF NOT EXISTS worker_commands(
            command_id TEXT PRIMARY KEY, hash TEXT NOT NULL, ack_id TEXT NOT NULL);
          CREATE TABLE IF NOT EXISTS cancel_checks(
            command_id TEXT PRIMARY KEY, deadline TEXT NOT NULL);
          CREATE TABLE IF NOT EXISTS navigation_guidance(
            step_id TEXT NOT NULL, cue_id TEXT NOT NULL, status TEXT NOT NULL,
            result TEXT, updated_at TEXT NOT NULL, PRIMARY KEY(step_id,cue_id));
          CREATE TABLE IF NOT EXISTS worker_outbox(
            seq INTEGER PRIMARY KEY AUTOINCREMENT, message_id TEXT UNIQUE NOT NULL,
            body TEXT NOT NULL, acked INTEGER NOT NULL DEFAULT 0);
          CREATE TABLE IF NOT EXISTS path_search_budgets(
            selection_id TEXT PRIMARY KEY, used_sec REAL NOT NULL,
            recovery_used INTEGER NOT NULL, updated_at TEXT NOT NULL);
        """)
        columns = {r[1] for r in self.db.execute("PRAGMA table_info(worker_outbox)")}
        if "superseded_by" not in columns:
            with self.db:
                self.db.execute("ALTER TABLE worker_outbox ADD COLUMN superseded_by TEXT")
        identities = [r[0] for r in self.db.execute("SELECT robot_id FROM worker_identity")]
        if identities and identities != [robot_id]:
            raise StepError("JOURNAL_ROBOT_MISMATCH")
        with self.db:
            self.db.execute("INSERT OR IGNORE INTO worker_identity VALUES(?)", (robot_id,))
        self.robot_id, self.session = robot_id, str(uuid.uuid4())
        self.sequence = 0
        for operation, raw in self.db.execute(
                "SELECT operation,body FROM worker_steps WHERE status IN ('ACCEPTED','RUNNING')").fetchall():
            step = json.loads(raw)
            self.finish(step, "RECOVERY_REQUIRED",
                        {"errorCode":"PROCESS_RESTART", "physicalStopConfirmed":False})
            self.emit("STEP_ERROR", {"status":"RECOVERY_REQUIRED", "errorCode":"PROCESS_RESTART",
                      "retryable":False, "details":{"code":"PROCESS_RESTART"}},
                      step, str(uuid.uuid4()))

    def path_search_state(self, selection_id):
        row = self.db.execute('SELECT used_sec,recovery_used FROM path_search_budgets WHERE selection_id=?',
                              (selection_id,)).fetchone()
        return (float(row[0]), int(row[1])) if row else (0., 0)

    def charge_path_search(self, selection_id, used_sec, recovery_used):
        with self.db:
            self.db.execute('INSERT INTO path_search_budgets VALUES(?,?,?,?) '
                            'ON CONFLICT(selection_id) DO UPDATE SET '
                            'used_sec=MAX(used_sec,excluded.used_sec),'
                            'recovery_used=MAX(recovery_used,excluded.recovery_used),updated_at=excluded.updated_at',
                            (selection_id, used_sec, recovery_used, utcnow()))
            # A selected destination has its own UUID. Retain enough recent
            # selections for reconnection without growing the SD journal forever.
            self.db.execute('DELETE FROM path_search_budgets WHERE selection_id IN '
                            '(SELECT selection_id FROM path_search_budgets ORDER BY updated_at DESC LIMIT -1 OFFSET 2048)')

    def guidance_start(self, step, cue):
        with self.db:
            cursor = self.db.execute('INSERT OR IGNORE INTO navigation_guidance VALUES(?,?,?,?,?)',
                (step['jobStepId'], cue, 'STARTED', None, utcnow()))
        return cursor.rowcount == 1

    def guidance_result(self, step, cue, status, result):
        with self.db:
            self.db.execute('UPDATE navigation_guidance SET status=?,result=?,updated_at=? WHERE step_id=? AND cue_id=?',
                (status, json.dumps(result), utcnow(), step['jobStepId'], cue))

    def emit(self, kind, payload, step=None, correlation=None):
        if self.db.execute("SELECT count(*) FROM worker_outbox WHERE acked=0 AND superseded_by IS NULL").fetchone()[0] >= 10000:
            raise StepError("OUTBOX_FULL")
        mid = str(uuid.uuid4())
        self.sequence += 1
        with self.db:
            cur = self.db.execute("INSERT INTO worker_outbox(message_id,body) VALUES(?,?)", (mid,"{}"))
            body = {"protocolVersion":"1.0", "messageId":mid,
                "operationKey":step["operationKey"] if step else mid,
                "correlationId":correlation or mid, "robotId":self.robot_id,
                "jobId":step["jobId"] if step else None,
                "jobStepId":step["jobStepId"] if step else None,
                "messageType":kind, "occurredAt":utcnow(), "producerSessionId":self.session,
                "sequenceNo":self.sequence, "payload":payload}
            self.db.execute("UPDATE worker_outbox SET body=? WHERE message_id=?", (canonical(body),mid))
        return body

    def transient(self, kind, payload):
        self.sequence += 1
        mid = str(uuid.uuid4())
        return {"protocolVersion":"1.0", "messageId":mid, "operationKey":mid,
            "correlationId":mid, "robotId":self.robot_id, "jobId":None, "jobStepId":None,
            "messageType":kind, "occurredAt":utcnow(), "producerSessionId":self.session,
            "sequenceNo":self.sequence, "payload":payload}

    def remember_command(self, command, event):
        with self.db:
            if command["commandType"] == "CANCEL_STEP":
                prior = self.db.execute("SELECT ack_id FROM worker_commands WHERE command_id=?",
                                        (command["commandId"],)).fetchone()
                if prior:
                    self.db.execute("UPDATE worker_outbox SET superseded_by=? WHERE message_id=?",
                                    (event["messageId"], prior[0]))
                self.db.execute("INSERT OR REPLACE INTO cancel_checks VALUES(?,?)",
                                (command["commandId"], command["expiresAt"]))
                if prior:
                    self.db.execute("UPDATE worker_commands SET ack_id=? WHERE command_id=?",
                                    (event["messageId"], command["commandId"]))
                    return
            self.db.execute("INSERT INTO worker_commands VALUES(?,?,?)",
                            (command["commandId"], self.command_digest(command), event["messageId"]))

    @staticmethod
    def command_digest(command):
        if command.get('commandType') == 'CANCEL_STEP':
            return digest({key: value for key, value in command.items()
                           if key not in ('expiresAt', 'transportSessionId')})
        return digest(command)

    def cached_command(self, command, *, recheck_cancel=False):
        row = self.db.execute(
            "SELECT c.hash,c.ack_id,o.body,t.deadline FROM worker_commands c "
            "LEFT JOIN worker_outbox o ON o.message_id=c.ack_id "
            "LEFT JOIN cancel_checks t ON t.command_id=c.command_id WHERE c.command_id=?",
                              (command["commandId"],)).fetchone()
        if not row:
            return None
        if row[0] != self.command_digest(command) and row[0] != digest(command):
            raise StepError("COMMAND_ID_CONFLICT")
        if recheck_cancel and row[2]:
            from .contracts import parse_timestamp
            ack = json.loads(row[2])
            last_check = row[3] or ack["occurredAt"]
            if (ack["payload"].get("accepted") is False
                    and parse_timestamp(command["expiresAt"]) > parse_timestamp(last_check)):
                return None
        with self.db:
            self.db.execute("UPDATE worker_outbox SET acked=0 WHERE message_id=?", (row[1],))
        return row[1]

    def previous(self, step):
        row = self.db.execute("SELECT hash,status,result FROM worker_steps WHERE operation=? OR step_id=?",
            (step["operationKey"],step["jobStepId"])).fetchone()
        if row:
            if row[0] != digest(step):
                raise StepError("STEP_IDENTITY_CONFLICT")
            return {"status":row[1], "result":json.loads(row[2]) if row[2] else None}
        return None

    def accept(self, step):
        if self.cancelled(step['jobId'], step['jobStepId']):
            raise StepError('OPERATION_CANCELLED')
        with self.db:
            self.db.execute("INSERT INTO worker_steps VALUES(?,?,?,?,?,?,NULL)",
                (step["operationKey"],step["jobStepId"],step["jobId"],digest(step),canonical(step),"ACCEPTED"))

    def cancel_operation(self, job_id, step_id):
        with self.db:
            self.db.execute('INSERT OR IGNORE INTO cancelled_operations VALUES(?,?,?)',
                            (job_id, step_id, utcnow()))

    def cancelled(self, job_id, step_id):
        return self.db.execute('SELECT 1 FROM cancelled_operations WHERE job_id=? AND step_id=?',
                               (job_id, step_id)).fetchone() is not None

    def cancellation_state(self, job_id, step_id):
        row = self.db.execute('SELECT body,status,result FROM worker_steps WHERE job_id=? AND step_id=?',
                              (job_id, step_id)).fetchone()
        return (json.loads(row[0]), row[1], json.loads(row[2]) if row[2] else {}) if row else None

    def interrupted_visit(self, step):
        # MQTT does not carry BE's resumedFromJobStepId. Check for an
        # interrupted observation since the last MOVE, then the last visit
        # of this workflow node in the same job.
        rows = self.db.execute('SELECT body,status FROM worker_steps WHERE job_id=? AND step_id<>? ORDER BY rowid DESC',
                               (step['jobId'], step['jobStepId']))
        since_move = True
        for raw, status in rows:
            prior = json.loads(raw)
            if since_move and prior.get('params', {}).get('sensing_type') == 'PATROL_FALL' and status == 'CANCELLED':
                return True
            if prior.get('stepType') == 'MOVE':
                if step['visitNo'] == 1:
                    return status == 'CANCELLED'
                since_move = False
            if prior.get('stepId') == step['stepId']:
                return status != 'SUCCEEDED' or prior.get('visitNo') != step['visitNo'] - 1
        # An old receipt may have been pruned or a cancel overtook its command.
        return step['visitNo'] > 1

    def set_running(self, step):
        with self.db:
            self.db.execute("UPDATE worker_steps SET status='RUNNING' WHERE operation=?", (step["operationKey"],))

    def finish(self, step, status, result):
        with self.db:
            self.db.execute("UPDATE worker_steps SET status=?,result=? WHERE operation=?",
                (status, canonical(result), step["operationKey"]))

    def pending(self):
        return [json.loads(r[0]) for r in self.db.execute(
            "SELECT body FROM worker_outbox WHERE acked=0 AND superseded_by IS NULL ORDER BY seq LIMIT 100")]

    def reissue_operator_reconciliations(self):
        """Publish offline operator receipts with this runtime's HELLO identity.

        Old envelopes remain immutable audit records. Execution receipts are never
        reissued: only a matching, locally reconciled cancellation may cross the
        CLI/runtime process boundary without asserting a physical stop.
        """
        pending = self.db.execute(
            "SELECT message_id,body FROM worker_outbox "
            "WHERE acked=0 AND superseded_by IS NULL ORDER BY seq").fetchall()
        receipts = [json.loads(r[0]) for r in self.db.execute('SELECT body FROM worker_outbox')]
        reissued = 0
        with self.db:
            for old_mid, raw in pending:
                old = json.loads(raw)
                payload = old.get('payload', {})
                if (old.get('messageType') != 'OPERATOR_RECONCILED'
                        or old.get('producerSessionId') == self.session
                        or old.get('robotId') != self.robot_id
                        or set(payload) != {'reason', 'status'} or payload.get('status') != 'CANCELLED'):
                    continue
                row = self.db.execute('SELECT body,status,result FROM worker_steps WHERE step_id=?',
                                      (old.get('jobStepId'),)).fetchone()
                if not row or row[1] != 'CANCELLED':
                    continue
                step, result = json.loads(row[0]), json.loads(row[2]) if row[2] else {}
                if (result.get('source') != 'LOCAL_OPERATOR' or result.get('reason') != payload.get('reason')
                        or not isinstance(payload.get('reason'), str) or not payload['reason'].strip()
                        or any(old.get(key) != step.get(key) for key in ('jobId', 'jobStepId', 'operationKey'))):
                    continue
                if not any(receipt.get('messageType') == 'COMMAND_ACK'
                           and receipt.get('robotId') == self.robot_id
                           and all(receipt.get(key) == step.get(key) for key in ('jobId', 'jobStepId', 'operationKey'))
                           and receipt.get('correlationId') == old.get('correlationId')
                           and receipt.get('payload', {}).get('commandType') == 'EXECUTE_STEP'
                           and receipt.get('payload', {}).get('commandId') == old.get('correlationId')
                           and receipt.get('payload', {}).get('accepted') is True for receipt in receipts):
                    continue
                mid = str(uuid.uuid4())
                self.sequence += 1
                envelope = {**old, 'messageId':mid, 'producerSessionId':self.session,
                            'sequenceNo':self.sequence, 'occurredAt':utcnow()}
                self.db.execute('INSERT INTO worker_outbox(message_id,body) VALUES(?,?)', (mid, canonical(envelope)))
                self.db.execute('UPDATE worker_outbox SET superseded_by=? WHERE message_id=?', (mid, old_mid))
                reissued += 1
        return reissued

    def ack(self, mid):
        with self.db:
            self.db.execute("UPDATE worker_outbox SET acked=1 WHERE message_id=?", (mid,))

    def is_acked(self, mid):
        row = self.db.execute("SELECT acked FROM worker_outbox WHERE message_id=?", (mid,)).fetchone()
        return bool(row and row[0])

    def states(self):
        return [{"jobId":r[0],"jobStepId":r[1],"operationKey":r[2],"status":r[3]}
            for r in self.db.execute("SELECT job_id,step_id,operation,status FROM worker_steps WHERE status IN ('ACCEPTED','RUNNING','RECOVERY_REQUIRED') OR rowid IN (SELECT rowid FROM worker_steps ORDER BY rowid DESC LIMIT 30)")]

    def blocked(self):
        return bool(self.db.execute("SELECT 1 FROM worker_steps WHERE status='RECOVERY_REQUIRED' LIMIT 1").fetchone())

    def stopped_move_settlements(self):
        pending = {event.get('jobStepId') for event in self.pending()}
        commands = {}
        for (body,) in self.db.execute('SELECT body FROM worker_outbox ORDER BY seq'):
            event = json.loads(body)
            payload = event.get('payload', {})
            command_id = payload.get('commandId')
            if (event.get('messageType') == 'COMMAND_ACK' and payload.get('commandType') == 'EXECUTE_STEP'
                    and isinstance(command_id,str) and command_id == event.get('correlationId')):
                key = (event.get('jobId'),event.get('jobStepId'),event.get('operationKey'))
                commands.setdefault(key,set()).add(command_id)
        candidates = []
        for sid, raw, status, result in self.db.execute(
                "SELECT step_id,body,status,result FROM worker_steps "
                "WHERE status IN ('RECOVERY_REQUIRED','FAILED','TIMED_OUT','CANCELLED')"):
            if status != 'RECOVERY_REQUIRED' and sid not in pending:
                continue
            step = json.loads(raw)
            evidence = json.loads(result) if result else {}
            if step.get('stepType') != 'MOVE' or evidence.get('physicalStopConfirmed') is not True:
                continue
            command_ids = commands.get((step['jobId'],sid,step['operationKey']),set())
            if len(command_ids) == 1:
                candidates.append(dict(jobId=step['jobId'],jobStepId=sid,
                    commandId=next(iter(command_ids)),operationKey=step['operationKey']))
        return candidates

    def settle_cancelled_move(self, candidate, receipt):
        """Retire a stopped MOVE only after BE confirms its matching terminal outcome."""
        from uuid import UUID
        if (not isinstance(receipt, dict) or receipt.get('robotId') != self.robot_id
                or any(receipt.get(key) != candidate[key] for key in
                       ('jobId','jobStepId','commandId','operationKey'))
                or receipt.get('status') not in ('CANCELLED','FAILED') or receipt.get('physicalStopConfirmed') is not True):
            raise StepError('CANCEL_SETTLEMENT_IDENTITY_MISMATCH')
        try:
            UUID(receipt['receiptId'])
            if receipt['status']=='FAILED':
                from .contracts import parse_timestamp
                if receipt.get('reconciliationOutcome')!='CONFIRM_FAILED':
                    raise ValueError()
                parse_timestamp(receipt['reconciledAt'])
        except (KeyError,ValueError,TypeError,AttributeError):
            raise StepError('CANCEL_SETTLEMENT_RECEIPT_INVALID') from None
        with self.db:
            if candidate not in self.stopped_move_settlements():
                raise StepError('CANCEL_SETTLEMENT_LOCAL_STATE_CHANGED')
            raw, status = self.db.execute('SELECT result,status FROM worker_steps WHERE step_id=?',
                                         (candidate['jobStepId'],)).fetchone()
            result = {**json.loads(raw),'status':receipt['status'],'previousStatus':status,
                      'settlement':receipt}
            self.db.execute('UPDATE worker_steps SET status=?,result=? WHERE step_id=?',
                            (receipt['status'],canonical(result),candidate['jobStepId']))
            superseded = []
            for mid, body in self.db.execute(
                    'SELECT message_id,body FROM worker_outbox WHERE acked=0 AND superseded_by IS NULL'):
                event = json.loads(body)
                if (event.get('jobId') == candidate['jobId'] and event.get('jobStepId') == candidate['jobStepId']
                        and event.get('operationKey') == candidate['operationKey']):
                    superseded.append((receipt['receiptId'],mid))
            self.db.executemany('UPDATE worker_outbox SET superseded_by=? WHERE message_id=? AND acked=0',
                                superseded)

    def reconcile(self, sid, reason, allow_terminal_failed_mapping=False):
        row = self.db.execute("SELECT body,status FROM worker_steps WHERE step_id=?", (sid,)).fetchone()
        if not row:
            raise StepError("STEP_NOT_RECOVERY_REQUIRED")
        step = json.loads(row[0])
        failed_mapping = (allow_terminal_failed_mapping and row[1] in {"FAILED", "TIMED_OUT", "CANCELLED"}
                          and step.get("stepType") == "EXECUTE_SENSING"
                          and step.get("params", {}).get("sensing_type") == "MAPPING")
        if row[1] != "RECOVERY_REQUIRED" and not failed_mapping:
            raise StepError("STEP_NOT_RECOVERY_REQUIRED")
        if not reason.strip():
            raise StepError("RECONCILIATION_REASON_REQUIRED")
        command_id = None
        superseded = []
        for mid, raw, acked in self.db.execute("SELECT message_id,body,acked FROM worker_outbox ORDER BY seq"):
            event = json.loads(raw)
            if event.get("jobStepId") != sid or event.get("operationKey") != step["operationKey"]:
                continue
            payload = event.get("payload", {})
            if event.get("messageType") == "COMMAND_ACK" and payload.get("commandType") == "EXECUTE_STEP":
                candidate = payload.get("commandId")
                if candidate and event.get("correlationId") == candidate:
                    command_id = candidate
            if not acked:
                superseded.append(mid)
        if command_id is None:
            raise StepError("RECONCILIATION_COMMAND_RECEIPT_MISSING")
        # Retain old events for audit; an explicit operator receipt replaces their delivery.
        self.finish(step, "CANCELLED", {"reason":reason,"source":"LOCAL_OPERATOR","previousStatus":row[1]})
        receipt = self.emit("OPERATOR_RECONCILED", {"reason":reason,"status":"CANCELLED"}, step, command_id)
        with self.db:
            self.db.executemany("UPDATE worker_outbox SET superseded_by=? WHERE message_id=? AND acked=0",
                                [(receipt["messageId"], mid) for mid in superseded])
        return receipt

    def close(self):
        self.db.close()
