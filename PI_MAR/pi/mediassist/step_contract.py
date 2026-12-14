"""MAR-STEP-2: resolved step commands; BE owns workflow transitions."""
import math
from datetime import datetime, timezone
from uuid import UUID
from jsonschema import Draft202012Validator, FormatChecker
from .contracts import StepError, canonical, parse_timestamp

CONTRACT = "MAR-STEP-2"
SUBPROTOCOL = "mar-step-v1"
VERSION = "0.14.4"
COMMISSIONING_UNLOCK_CAPABILITY = "commissioning-unlock-v1"
UUID_SCHEMA = {"type": "string", "format": "uuid"}

def obj(properties, required=None):
    return {"type": "object", "properties": properties,
            "required": list(properties) if required is None else required, "additionalProperties": False}

def text(enum=None):
    return {"enum": enum} if enum else {"type": "string", "minLength": 1, "maxLength": 2000}

PARAMS = {
    "INTERACT": obj({"prompt_key": text(), "action": {"const": "SPEAK"},
        "data": obj({"text": {"type": "string", "minLength": 1, "maxLength": 500, "pattern": r"\S"},
                     "language_code": text(["vi", "en"]),
                     "speed_wpm": {"type": "integer", "minimum": 80, "maximum": 220},
                     "volume": {"type": "integer", "minimum": 0, "maximum": 100}}, ["text"])}),
    "MOVE": obj({"map_id": UUID_SCHEMA, "endpoint_id": UUID_SCHEMA,
                 "mode": text(["NORMAL", "ESCORT", "PATROL"]),
                 "max_speed_mps": {"type": "number", "exclusiveMinimum": 0, "maximum": 0.8},
                 "max_angular_speed_rps": {"type": "number", "minimum": 0.1, "maximum": 0.8}},
                ["map_id", "endpoint_id", "mode", "max_speed_mps"]),
    "CONTROL_HARDWARE": obj({"compartment_id": text(),
        "action": text(["LOCK_COMPARTMENT", "UNLOCK_COMPARTMENT"]),
        "authorization": obj({"mode": text(["STAFF_VERIFIED"]),
            "verification_id": UUID_SCHEMA, "actor_account_id": UUID_SCHEMA,
            "purpose": text(["DELIVERY_SENDER", "DELIVERY_RECEIVER", "DELIVERY_SOS"]),
            "valid_until": {"type": "string", "format": "date-time"}})},
        ["compartment_id", "action"]),
    "EXECUTE_SENSING": obj({"sensing_type": text(["ROBOT_HEALTH", "SIDE_CLEARANCE",
                            "CROWD_DENSITY", "RESTRICTED_ZONE", "PATROL_FALL"]),
        "zone_id": UUID_SCHEMA, "window_sec": {"type": "number", "minimum": 0, "maximum": 30},
        "fall_detection": {"type": "boolean"}},
        ["sensing_type"]),
    "WAIT": obj({"wait_type": text(["DURATION", "EVENT"]),
        "duration_sec": {"type": "number", "minimum": 1, "maximum": 3600},
        "event_type": text(), "correlation_key": text()}, ["wait_type"]),
}
PARAMS['MOVE']['properties']['path_search'] = obj({
    'budget_sec': {'type': 'number', 'minimum': 5, 'maximum': 30},
    'max_recovery_attempts': {'type': 'integer', 'minimum': 0, 'maximum': 1},
    'selection_id': UUID_SCHEMA, 'fallback_trigger': {'const': 'ON_PATH_UNAVAILABLE'}})
SENSING_BASE = PARAMS["EXECUTE_SENSING"]
MAPPING_PARAMS = {
    "oneOf": [obj({"sensing_type":{"const":"MAPPING"},"action":{"const":"START"},
                    "mapping_session_id":UUID_SCHEMA,"preview_rate_hz":{"type":"number","minimum":0.2,"maximum":1}},
                   ["sensing_type","action","mapping_session_id"]),
              obj({"sensing_type":{"const":"MAPPING"},"action":{"const":"SAVE"},
                   "mapping_session_id":UUID_SCHEMA,"artifact_id":UUID_SCHEMA}),
              obj({"sensing_type":{"const":"MAPPING"},"action":{"const":"STOP"},
                   "mapping_session_id":UUID_SCHEMA})]}
VOICE_PARAMS=obj({"sensing_type":{"const":"VOICE_CAPTURE"},
    "duration_sec":{"type":"integer","minimum":1,"maximum":15},"language_code":{"enum":["vi","en"]}})
LOOPBACK_PARAMS=obj({"sensing_type":{"const":"AUDIO_LOOPBACK"},
    "duration_sec":{"type":"integer","minimum":1,"maximum":15},"volume":{"type":"integer","minimum":0,"maximum":100}})
PARAMS["EXECUTE_SENSING"] = {"oneOf":[SENSING_BASE,MAPPING_PARAMS,VOICE_PARAMS,LOOPBACK_PARAMS]}
STEP_SCHEMA = obj({
    "jobId": UUID_SCHEMA, "jobStepId": UUID_SCHEMA, "stepId": UUID_SCHEMA,
    "stepCode": text(), "stepType": text(["MOVE","INTERACT","DATA_SERVICE","AUTHENTICATE",
        "CONTROL_HARDWARE","HANDLE_PAYLOAD","EXECUTE_SENSING","NOTIFY","WAIT","CHECK_CONDITION","SET_CONTEXT"]),
    "visitNo": {"type": "integer", "minimum": 1},
    "operationKey": {"type": "string", "minLength": 1, "maxLength": 150},
    "timeoutSec": {"type": "number", "minimum": 1, "maximum": 3605},
    "params": {"type": "object"}
})
COMMAND_SCHEMA = obj({
    "protocolVersion": {"const": "1.0"}, "contract": {"const": CONTRACT},
    "messageType": {"const": "COMMAND"}, "commandId": UUID_SCHEMA,
    "correlationId": UUID_SCHEMA, "robotId": UUID_SCHEMA,
    "commandType": text(["EXECUTE_STEP","CANCEL_STEP"]),
    "expiresAt": {"type": "string", "format": "date-time"},
    "step": STEP_SCHEMA, "jobId": UUID_SCHEMA, "jobStepId": UUID_SCHEMA
}, ["protocolVersion","contract","messageType","commandId","correlationId",
    "robotId","commandType","expiresAt"])
COMMAND_SCHEMA["oneOf"] = [
    {"properties":{"commandType":{"const":"EXECUTE_STEP"}}, "required":["step"],
     "not":{"anyOf":[{"required":["jobId"]},{"required":["jobStepId"]}]}},
    {"properties":{"commandType":{"const":"CANCEL_STEP"}}, "required":["jobId","jobStepId"],
     "not":{"required":["step"]}}
]
COMMAND_SCHEMA['properties']['navigationContext']=obj({
    'session_id':UUID_SCHEMA,'map_id':UUID_SCHEMA,'map_asset_hash':{'type':'string','pattern':'^[a-f0-9]{64}$'},
    'initialization_revision':{'type':'integer','minimum':1},'profile_hash':{'type':'string','pattern':'^[a-f0-9]{64}$'}})

COMMAND_SCHEMA['properties']['startMode']={'const':'ACCEPT_AND_START'}
COMMAND_SCHEMA['properties']['commissioningUnlock']={'const':True}
COMMAND_SCHEMA['allOf']=[{'if':{'required':['startMode']},'then':{
    'required':['step','navigationContext'],
    'properties':{'commandType':{'const':'EXECUTE_STEP'},'step':{'properties':{'stepType':{'const':'MOVE'}}}}}}]

def validate(value, schema):
    # Reject Python's permissive NaN/Infinity before serialization or ROS calls.
    canonical(value)
    errors = list(Draft202012Validator(schema, format_checker=FormatChecker()).iter_errors(value))
    if errors:
        raise StepError("INVALID_COMMAND", errors[0].message[:300])

def expiry(value):
    try:
        return parse_timestamp(value)
    except ValueError:
        raise StepError("INVALID_EXPIRY") from None


def require_current_unlock_grant(params):
    grant = params.get('authorization')
    if not isinstance(grant,dict) or grant.get('mode')!='STAFF_VERIFIED':
        raise StepError('STAFF_VERIFICATION_REQUIRED')
    if expiry(grant['valid_until']) <= datetime.now(timezone.utc):
        raise StepError('STAFF_VERIFICATION_EXPIRED')
    return grant


def hardware_authorization_mode(step, cfg):
    params = step["params"]
    has_grant = "authorization" in params
    commissioning = step.get("commissioningUnlock") is True
    if params["action"] == "LOCK_COMPARTMENT":
        if has_grant:
            raise StepError("UNEXPECTED_STAFF_VERIFICATION")
        if commissioning:
            raise StepError("INVALID_COMMISSIONING_UNLOCK")
        return "DEVICE_COMMAND"
    policy = cfg["unlock_policy"]
    if commissioning:
        if has_grant or policy != "STAFF_VERIFIED" or cfg.get("allow_commissioning_unlock") is not True:
            raise StepError("COMMISSIONING_UNLOCK_NOT_ALLOWED")
        return "COMMISSIONING_ONLY"
    if policy == "STAFF_VERIFIED":
        grant = require_current_unlock_grant(params)
        if (step.get("stepCode") == "UNLOCK_SOS") != (grant["purpose"] == "DELIVERY_SOS"):
            raise StepError("STAFF_VERIFICATION_PURPOSE_MISMATCH")
        return policy
    if policy == "COMMISSIONING_ONLY" and not has_grant:
        return policy
    raise StepError("STAFF_VERIFICATION_REQUIRED")


def validate_command(command, robot_id, check_expiry=True):
    validate(command, COMMAND_SCHEMA)
    if command["robotId"] != robot_id:
        raise StepError("WRONG_ROBOT")
    if command.get("commissioningUnlock"):
        step = command.get("step", {})
        params = step.get("params", {})
        if (command["commandType"] != "EXECUTE_STEP" or step.get("stepType") != "CONTROL_HARDWARE"
                or params.get("action") != "UNLOCK_COMPARTMENT" or "authorization" in params):
            raise StepError("INVALID_COMMISSIONING_UNLOCK")
    if check_expiry and expiry(command["expiresAt"]) <= datetime.now(timezone.utc):
        raise StepError("COMMAND_EXPIRED")

def validate_step(step, cfg, hardware):
    kind, p = step["stepType"], step["params"]
    if kind == "AUTHENTICATE":
        raise StepError("AUTHENTICATE_NOT_IMPLEMENTED")
    if kind not in PARAMS or (kind == "WAIT" and p.get("wait_type") == "EVENT"):
        raise StepError("SERVER_STEP_REQUIRED")
    validate(p, PARAMS[kind])
    if kind not in cfg["enabled_step_types"]:
        raise StepError("STEP_NOT_ENABLED")
    if kind == "INTERACT":
        if not cfg.get("speech", {}).get("enabled"):
            raise StepError("SPEECH_NOT_ENABLED")
        if step["timeoutSec"] < 5:
            raise StepError("TIMEOUT_TOO_SHORT")
    if kind == "MOVE":
        if 'path_search' in p:
            from .path_search import policy
            policy(p['path_search'])
            if step['timeoutSec'] < p['path_search']['budget_sec'] + 5:
                raise StepError('PATH_SEARCH_STOP_RESERVE_REQUIRED')
        if "nav2" not in hardware["capabilities"]:
            raise StepError("CAPABILITY_MISSING", "nav2")
        if p["map_id"] != hardware["map_id"] or p["endpoint_id"] not in hardware["endpoints"]:
            raise StepError("ENDPOINT_OR_MAP_NOT_SYNCED")
        if p["max_speed_mps"] > hardware["max_speed_mps"]:
            raise StepError("SPEED_POLICY_EXCEEDED")
    if kind == "CONTROL_HARDWARE":
        if p["compartment_id"] not in cfg["compartments"]:
            raise StepError("COMPARTMENT_NOT_CONFIGURED")
        hardware_authorization_mode(step, cfg)
    if kind == "WAIT":
        if set(p) != {"wait_type","duration_sec"} or p["wait_type"] != "DURATION":
            raise StepError("INVALID_WAIT_PARAMS")
        if step["timeoutSec"] < p["duration_sec"] + 1:
            raise StepError("TIMEOUT_TOO_SHORT")
    if kind == "EXECUTE_SENSING":
        if p["sensing_type"] == "AUDIO_LOOPBACK":
            if not cfg.get("speech",{}).get("enabled"):
                raise StepError("SPEECH_NOT_ENABLED")
            if step["timeoutSec"] < 35:
                raise StepError("TIMEOUT_TOO_SHORT")
            return step
        if p["sensing_type"] == "VOICE_CAPTURE":
            if not cfg.get("speech",{}).get("enabled"):
                raise StepError("SPEECH_NOT_ENABLED")
            if step["timeoutSec"] < 65:
                raise StepError("TIMEOUT_TOO_SHORT")
            return step
        if p["sensing_type"] == "MAPPING":
            if not cfg["mapping"]["enabled"]:
                raise StepError("MAPPING_NOT_ENABLED")
            # Starting a stationary scan does not grant a motion lease.
            minimum = {"START":cfg["mapping"]["start_timeout_sec"]+10,"SAVE":60,"STOP":15}[p["action"]]
            if step["timeoutSec"] < minimum:
                raise StepError("TIMEOUT_TOO_SHORT")
            return step
        ai = p["sensing_type"] in ("CROWD_DENSITY","RESTRICTED_ZONE")
        if ai and "zone_id" not in p:
            raise StepError("ZONE_REQUIRED")
        if ai and not cfg["ai"]["enabled"]:
            raise StepError("AI_PROVIDER_NOT_CONFIGURED")
        fall_only = p['sensing_type'] == 'PATROL_FALL'
        if fall_only and (p.get('fall_detection') is not True or 'zone_id' in p):
            raise StepError('PATROL_FALL_PARAMS_INVALID')
        fall_monitor = cfg['ai'].get('patrol_fall', {})
        window = p.get('window_sec', 0)
        minimum_window = 1.5 if fall_only and fall_monitor.get('mode') == 'CONTINUOUS' else 3.
        if p.get('fall_detection') and (not (ai or fall_only) or not cfg.get('navigation_session')
                or not fall_monitor.get('enabled') or window < minimum_window):
            raise StepError('PATROL_FALL_NOT_READY')
        if (p['sensing_type'] == 'RESTRICTED_ZONE' and cfg['ai'].get('restricted_zone')
                and p.get('window_sec', 0) < 1.):
            raise StepError('AI_OBSERVATION_WINDOW_REQUIRED')
        if step["timeoutSec"] < p.get("window_sec", 0) + 1:
            raise StepError("TIMEOUT_TOO_SHORT")
    return step


def validate_result(step, data):
    canonical(data)
    if not isinstance(data, dict):
        raise StepError("INVALID_STEP_OUTPUT")
    kind, p = step["stepType"], step["params"]
    if kind == "INTERACT" and (data.get("completed") is not True or data.get("action") != "SPEAK"
                               or data.get("prompt_key") != p["prompt_key"] or data.get("source") != "AUDIO_CLIENT"):
        raise StepError("INVALID_SPEECH_OUTPUT")
    if kind == "MOVE" and (data.get("reached") is not True or data.get("endpoint_id") != p["endpoint_id"]):
        raise StepError("INVALID_MOVE_OUTPUT")
    if kind == "CONTROL_HARDWARE":
        expected = 1500 if p["action"] == "LOCK_COMPARTMENT" else 2400
        staff = p["action"] == "UNLOCK_COMPARTMENT" and p.get('authorization',{}).get('mode') == 'STAFF_VERIFIED'
        if (data.get("published") is not True or data.get("verified") is not False
            or data.get("controller_ack") is not staff or data.get("position_raw") != expected
            or data.get("ros_servo_id") != 4):
            raise StepError("INVALID_SERVO_OUTPUT")
        if staff and data.get('authorization_mode')!='STAFF_VERIFIED':
            raise StepError('INVALID_SERVO_AUTHORIZATION_OUTPUT')
    if kind == "WAIT" and (data.get("completed") is not True or data.get("wake_reason") != "DURATION"):
        raise StepError("INVALID_WAIT_OUTPUT")
    if kind == "EXECUTE_SENSING":
        if data.get("sensing_type") != p["sensing_type"] or not isinstance(data.get("metrics"), dict):
            raise StepError("INVALID_SENSING_OUTPUT")
        if p["sensing_type"] == "AUDIO_LOOPBACK":
            m=data['metrics']
            if (type(m.get('duration_sec')) not in (int,float) or not math.isfinite(m['duration_sec'])
                    or abs(m['duration_sec']-p['duration_sec'])>.1 or m.get('volume')!=p['volume']
                    or m.get('sample_rate_hz')!=16000 or m.get('channels')!=1 or m.get('bits_per_sample')!=16
                    or m.get('original_recording') is not True or m.get('playback_completed') is not True
                    or m.get('audible_verified') is not False
                    or any(type(m.get(k)) not in (int,float) or not math.isfinite(m[k]) or not 0<=m[k]<=1 for k in ('rms','peak'))):
                raise StepError("INVALID_AUDIO_LOOPBACK_OUTPUT")
        if p["sensing_type"] == "VOICE_CAPTURE":
            m=data['metrics'];text=m.get('text')
            if (not isinstance(text,str) or not text.strip() or len(text)>2000
                    or m.get('playback_text')!=text[:500] or m.get('language_code')!=p['language_code']
                    or type(m.get('duration_sec')) not in (int,float) or not math.isfinite(m['duration_sec'])
                    or abs(m['duration_sec']-p['duration_sec'])>.1
                    or m.get('sample_rate_hz')!=16000 or m.get('channels')!=1 or m.get('bits_per_sample')!=16
                    or type(m.get('processing_ms')) is not int or m['processing_ms']<0):
                raise StepError("INVALID_VOICE_CAPTURE_OUTPUT")
        if "captured_at" not in data:
            raise StepError("SENSING_TIMESTAMP_REQUIRED")
        if p["sensing_type"] in ("CROWD_DENSITY", "RESTRICTED_ZONE") and data.get("zone_id") != p["zone_id"]:
            raise StepError("SENSING_ZONE_MISMATCH")
    return data
