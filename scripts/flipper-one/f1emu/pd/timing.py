"""Timing and counters (PD R3.2 table 7.9, CTS appendix E), us."""


MS = 1000
T = {
    "tTransmit": 195, "tReceive": (900, 1100), "tRetry": 195, "tInterFrameGap": 25,
    "tFirstSourceCap": 250 * MS, "tTypeCSendSourceCap": (100 * MS, 200 * MS),
    "tTypeCSinkWaitCap": (310 * MS, 620 * MS), "tSenderResponse": (27 * MS, 50 * MS),
    "tReceiverResponse": 15 * MS, "tSrcTransReq": 325 * MS, "tSrcTransition": (25 * MS, 35 * MS),
    "tPSTransition": (450 * MS, 550 * MS), "tPSSourceOff": (750 * MS, 920 * MS),
    "tPSSourceOn": (390 * MS, 480 * MS), "tPSHardReset": (25 * MS, 35 * MS), "tSafe0V": 650 * MS,
    "tSrcRecover": (660 * MS, 1000 * MS), "tSrcTurnOn": 275 * MS, "tSinkTx": (16 * MS, 20 * MS),
    "tSinkRequest": 100 * MS, "tSrcHoldsBus": 50 * MS, "tSinkDelay": 5 * MS,
    "tChunkingNotSupported": (40 * MS, 50 * MS), "tHardResetComplete": (4 * MS, 5 * MS),
    "tHardReset": 5 * MS, "tSoftReset": 15 * MS, "tSendHardReset": 15 * MS, "tProtErrSoftReset": 15 * MS,
    "tSrcSwapStdby": 650 * MS, "tNewSrc": 275 * MS, "tSwapSourceStart": 20 * MS,
    "tCtsErrorRecovery": 15 * MS, "tCtsSenderResponse": 50 * MS, "tCtsSnkRequest": 25260, "tCtsSrcAccept": 25760,
    "tCtsAfterLastPoint": 500 * MS, "tCtsGoodCRC": 10 * MS, "tCtsHardReset": 15 * MS,
    "tVCONNSourceOff": 25 * MS, "tVCONNSourceOn": 50 * MS, "tVCONNSourceTimeout": (100 * MS, 200 * MS),
    "tVCONNSwapWait": 100 * MS, "tDRSwapWait": 100 * MS, "tCtsWait": 1000 * MS,
    "tChunkReceiverRequest": 15 * MS, "tPPSRequest": 10000 * MS, "tPPSTimeout": (12000 * MS, 15000 * MS),
    "tBISTCarrierMode": 300 * MS, "tBISTContMode": (30 * MS, 60 * MS), "tCtsBIST": 15 * MS,
    "tSafe5V": 275 * MS, "tSrcReady": 285 * MS, "tCapabilitiesMismatchResponse": 2000 * MS,
    "tPRSwapWait": 100 * MS,
}
N = {"nRetryCount": 2, "nRetryCountRev2": 3, "nHardResetCount": 2, "nCapsCount": 50, "nBusyCount": 5,
     "nCtsWaitCount": 20}
V_SAFE5V_MIN = 4750
V_SAFE0V_MAX = 800
V_SAFE5V_MAX = 5500
