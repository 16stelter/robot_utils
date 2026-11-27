from enum import IntEnum

class MsgType(IntEnum):
    ADVERTISE = 0x01
    TOPIC = 0x02
    SRV_REQ = 0x03
    SRV_RESP = 0x04
    ACT_GOAL = 0x05
    ACT_GOAL_RESP = 0x06
    ACT_FEEDBACK = 0x07
    ACT_RESULT = 0x08
    ACT_CANCEL = 0x09
    ACK = 0x0A


CLIENT_TYPES = {
    MsgType.ADVERTISE,
    MsgType.TOPIC,
    MsgType.SRV_RESP,
    MsgType.ACT_GOAL_RESP,
    MsgType.ACT_FEEDBACK,
    MsgType.ACT_RESULT,
    MsgType.ACK,
}

SERVER_TYPES = {
    MsgType.TOPIC,
    MsgType.SRV_REQ,
    MsgType.ACT_GOAL,
    MsgType.ACT_CANCEL,
    MsgType.ACK,
}