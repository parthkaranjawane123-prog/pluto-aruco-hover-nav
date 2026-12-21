#!/usr/bin/env python3
import argparse
import os
import shutil
import sys

HERE = os.path.dirname(os.path.abspath(__file__))


def edit(path, pairs):
    s = open(path).read()
    for a, b in pairs:
        if s.count(a) != 1:
            sys.exit(f'{path}: anchor found {s.count(a)} times:\n{a}')
        s = s.replace(a, b)
    open(path, 'w').write(s)


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument('tree')
    ap.add_argument('--defaults', default=os.path.join(HERE, 'src', 'elq_defaults.h'))
    a = ap.parse_args()
    M = os.path.join(a.tree, 'src', 'main')
    d = os.path.join(M, 'elq')
    os.makedirs(d, exist_ok=True)
    for f in ('elq.c', 'elq.h', 'elq_params.h'):
        shutil.copy(os.path.join(HERE, 'src', f), d)
    c = open(os.path.join(d, 'elq.c')).read()
    open(os.path.join(d, 'elq.c'), 'w').write('#define ELQ_FIRMWARE_TREE\n' + c)
    shutil.copy(a.defaults, os.path.join(d, 'elq_defaults.h'))
    shutil.copy(os.path.join(HERE, 'fc', 'elq_fc.cpp'), d)

    edit(os.path.join(M, 'mw.cpp'), [
        ("    annexCode ( );\n\n    if ( masterConfig.rxConfig.rcSmoothing ) {",
         "#ifdef ELQ_ONBOARD\n    elqFcLoop ( );    // onboard estimator + LQR: its sticks into rcData before annexCode ( )\n#endif\n"
         "    annexCode ( );\n\n    if ( masterConfig.rxConfig.rcSmoothing ) {"),
        ("static void batteryCriticalAutoLand ( void ) {\n",
         "#ifdef ELQ_ONBOARD\nvoid elqFcLoop ( void );\nextern \"C\" bool elqFcOwnsFlight ( void );\n#endif\n\n"
         "static void batteryCriticalAutoLand ( void ) {\n#ifdef ELQ_ONBOARD\n"
         "  if ( elqFcOwnsFlight ( ) ) return;    // elq lands itself on its estimate ( it sees the critical flag )\n#endif\n"),
    ])

    edit(os.path.join(M, 'mw.cpp'), [
        ("void processRx ( void ) {\n",
         "#ifdef ELQ_ONBOARD\nextern \"C\" bool elqFcOwnsFlight ( void );\n#endif\n\nvoid processRx ( void ) {\n"),
        ("  if ( throttleStatus == THROTTLE_LOW && ! altHoldKeepRateITerm ( ) ) {",
         "#ifdef ELQ_ONBOARD\n  if ( throttleStatus == THROTTLE_LOW && ! altHoldKeepRateITerm ( ) && ! elqFcOwnsFlight ( ) ) {\n#else\n"
         "  if ( throttleStatus == THROTTLE_LOW && ! altHoldKeepRateITerm ( ) ) {\n#endif"),
        ("    if ( masterConfig.rxConfig.rcSmoothing ) {\n      filterRc ( );",
         "#ifdef ELQ_ONBOARD\n    if ( masterConfig.rxConfig.rcSmoothing && ! elqFcOwnsFlight ( ) ) {\n#else\n"
         "    if ( masterConfig.rxConfig.rcSmoothing ) {\n#endif\n      filterRc ( );"),
    ])

    edit(os.path.join(M, 'flight', 'mixer.cpp'), [
        ("    // motors for non-servo mixes\n    for (i = 0; i < motorCount; i++) {\n"
         "        motor[i] = rcCommand[THROTTLE] * currentMixer[i].throttle + axisPID[PITCH] * currentMixer[i].pitch + axisPID[ROLL] * currentMixer[i].roll + -mixerConfig->yaw_motor_direction * axisPID[YAW] * currentMixer[i].yaw;\n    }\n",
         "    // motors for non-servo mixes\n    for (i = 0; i < motorCount; i++) {\n"
         "        motor[i] = rcCommand[THROTTLE] * currentMixer[i].throttle + axisPID[PITCH] * currentMixer[i].pitch + axisPID[ROLL] * currentMixer[i].roll + -mixerConfig->yaw_motor_direction * axisPID[YAW] * currentMixer[i].yaw;\n    }\n"
         "#ifdef ELQ_ONBOARD\n"
         "    bool elqLift = elqFcLiftFirst() && motorCount >= 4;\n"
         "    if (!elqLift) elqFcYawShare(1.0f, false);\n"
         "    if (elqLift) {\n"
         "        // largest share s of the yaw part that keeps every motor inside [minthrottle, maxthrottle]\n"
         "        float s = 1.0f;\n"
         "        for (i = 0; i < motorCount; i++) {\n"
         "            float yaw_i = -mixerConfig->yaw_motor_direction * axisPID[YAW] * currentMixer[i].yaw;\n"
         "            float base = (float)motor[i] - yaw_i;\n"
         "            float lim = 1.0f;\n"
         "            if (yaw_i > 0.5f) lim = ((float)escAndServoConfig->maxthrottle - base) / yaw_i;\n"
         "            if (yaw_i < -0.5f) lim = ((float)escAndServoConfig->minthrottle - base) / yaw_i;\n"
         "            if (lim < 0.0f) lim = 0.0f;\n"
         "            if (lim < s) s = lim;\n"
         "        }\n"
         "        s = elqFcYawShare(s, true);\n"
         "        if (s < 1.0f) {\n"
         "            for (i = 0; i < motorCount; i++) {\n"
         "                float yaw_i = -mixerConfig->yaw_motor_direction * axisPID[YAW] * currentMixer[i].yaw;\n"
         "                float m = (float)motor[i] - (1.0f - s) * yaw_i;\n"
         "                motor[i] = (int16_t)(m >= 0.0f ? m + 0.5f : m - 0.5f);\n"
         "            }\n"
         "        }\n"
         "    }\n"
         "#endif\n"),
        ("void mixTable(void)\n{\n",
         "#ifdef ELQ_ONBOARD\nextern \"C\" bool elqFcLiftFirst ( void );\nextern \"C\" float elqFcYawShare ( float s, bool active );\n#endif\n\nvoid mixTable(void)\n{\n"),
    ])

    edit(os.path.join(M, 'flight', 'failsafe.cpp'), [
        ("static failsafeState_t failsafeState;",
         "static failsafeState_t failsafeState;\n\n#ifdef ELQ_ONBOARD\nextern \"C\" bool elqFcOwnsFlight ( void );\n#endif"),
        ("          // directly using Land command after rx loss detected\n          if ( ! receivingRxData ) {",
         "          // directly using Land command after rx loss detected ( not while the onboard elq flies: it lands itself )\n"
         "#ifdef ELQ_ONBOARD\n          if ( ! receivingRxData && ! elqFcOwnsFlight ( ) ) {\n#else\n          if ( ! receivingRxData ) {\n#endif"),
    ])

    edit(os.path.join(M, 'io', 'serial_msp.cpp'), [
        ("static mspPort_t *currentPort;\n",
         "static mspPort_t *currentPort;\n\n#ifdef ELQ_ONBOARD\nextern \"C\" int elqFcMspIn ( uint8_t cmd, const uint8_t *p, int n );\n"
         "extern \"C\" int elqFcMspReply ( uint8_t cmd, const uint8_t *req, int nreq, uint8_t *out, int cap );\n"
         "#define MSP_ELQ_POSE   226\n#define MSP_ELQ_STATUS 227\n#define MSP_ELQ_SETPAR 229\n#define MSP_ELQ_GETPAR 230\n#define MSP_ELQ_DIAG   231\n#endif\n"),
        ("static bool processOutCommand ( uint8_t cmdMSP ) {\n",
         "static bool processOutCommand ( uint8_t cmdMSP ) {\n#ifdef ELQ_ONBOARD\n"
         "  if ( cmdMSP == MSP_ELQ_STATUS || cmdMSP == MSP_ELQ_GETPAR || cmdMSP == MSP_ELQ_DIAG ) {\n"
         "    uint8_t req [ 4 ] = { 0, 0, 0, 0 }, out [ 176 ];\n"
         "    int nreq = currentPort->dataSize < 4 ? currentPort->dataSize : 4;\n"
         "    for ( int k = 0; k < nreq; k++ ) req [ k ] = read8 ( );\n"
         "    int n = elqFcMspReply ( cmdMSP, req, nreq, out, sizeof out );\n"
         "    if ( n < 0 ) return false;\n"
         "    headSerialReply ( ( uint8_t ) n );\n"
         "    for ( int k = 0; k < n; k++ ) serialize8 ( out [ k ] );\n"
         "    return true;\n  }\n#endif\n"),
        ("  switch ( currentPort->cmdMSP ) {\n    case MSP_SELECT_SETTING:",
         "#ifdef ELQ_ONBOARD\n  if ( currentPort->cmdMSP == MSP_ELQ_POSE || currentPort->cmdMSP == MSP_ELQ_SETPAR ) {\n"
         "    uint8_t buf [ INBUF_SIZE ];\n    int n = currentPort->dataSize;\n"
         "    for ( int k = 0; k < n; k++ ) buf [ k ] = read8 ( );\n"
         "    if ( elqFcMspIn ( currentPort->cmdMSP, buf, n ) < 0 ) {\n      headSerialError ( 0 );\n      return true;\n    }\n"
         "    headSerialReply ( 0 );\n    return true;\n  }\n#endif\n"
         "  switch ( currentPort->cmdMSP ) {\n    case MSP_SELECT_SETTING:"),
    ])

    edit(os.path.join(M, 'io', 'serial_msp.cpp'), [
        ("    setCurrentPort ( candidatePort );\n\n    while ( serialRxBytesWaiting ( mspSerialPort ) ) {\n",
         "    setCurrentPort ( candidatePort );\n#ifdef ELQ_ONBOARD\n    int elqBurst = 0;\n#endif\n\n"
         "    while ( serialRxBytesWaiting ( mspSerialPort ) ) {\n"),
        ("        mspProcessReceivedCommand ( );\n        break;    // process one command at a time so as not to block.",
         "        mspProcessReceivedCommand ( );\n#ifdef ELQ_ONBOARD\n"
         "        if ( ( currentPort->cmdMSP == MSP_ELQ_POSE || currentPort->cmdMSP == MSP_SET_RAW_RC ) && ++elqBurst < 8 ) continue;\n"
         "#endif\n        break;    // process one command at a time so as not to block."),
    ])

    edit(os.path.join(a.tree, 'Makefile'), [
        ("\t\t\t\t\t\tAPI-Src/RGB-LED.cpp \\\n",
         "\t\t\t\t\t\tAPI-Src/RGB-LED.cpp \\\n\t\t\t\t\t\telq/elq.c \\\n\t\t\t\t\t\telq/elq_fc.cpp \\\n"),
    ])
    print('patched', a.tree)


if __name__ == '__main__':
    main()
