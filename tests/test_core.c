#include "CarEngine.h"
#include "CarConfig.h"
#include "CarStorage.h"
#include "SecureCommunication.h"
#include <string.h>
#define CHECK(x) do { if (!(x)) return __LINE__; } while (0)
static bool key, pulse;
static unsigned pulseCount, eventCount;
static CarResult lastResult;
static void Key(bool on) { key=on; }
static void Button(bool on) { if (on && !pulse) ++pulseCount; pulse=on; }
static void Event(CarResult r, uint32_t request) { (void)request; lastResult=r; ++eventCount; }
static CarEngineIo io={Key,Button,Event};
static uint8_t nor[8192], backup[8192];
static int failAfter=-1;
static bool readFail;
static unsigned writeFailures, flashAccesses;
bool W25Q_Read(W25Q_HandleTypeDef *d, uint32_t addr, uint8_t *data, uint32_t len)
{
    (void)d;
    ++flashAccesses;
    if (readFail || addr+len>sizeof(nor)) return false;
    memcpy(data,nor+addr,len); return true;
}
bool W25Q_Write(W25Q_HandleTypeDef *d, uint32_t addr, const uint8_t *data, uint32_t len)
{
    (void)d;
    ++flashAccesses;
    if (writeFailures) {
        --writeFailures;
        return false;
    }
    if (addr+len>sizeof(nor)) return false;
    for (uint32_t i=0;i<len;++i) {
        if (failAfter==0) return false;
        if (failAfter>0) --failAfter;
        if ((nor[addr+i]&data[i])!=data[i]) return false;
        nor[addr+i]&=data[i];
    }
    return true;
}
bool W25Q_EraseSector(W25Q_HandleTypeDef *d, uint32_t addr)
{
    (void)d;
    ++flashAccesses;
    if (addr%4096u || addr+4096u>sizeof(nor)) return false;
    memset(nor+addr,255,4096u); return true;
}
static int EngineTests(void)
{
    CarEngine e;
    CarEngine_Init(&e,&io,900u);
    CarEngine_SetThresholds(&e,13160u,13150u);
    CHECK(!key && !pulse && e.status==CAR_ENGINE_UNKNOWN);
    CHECK(CarEngine_Start(&e,0u,12000u,false,1u)==CAR_RESULT_SENSOR_ERROR);
    CarEngine_Process(&e,0u,13149u,true);
    CHECK(e.status==CAR_ENGINE_STOPPED);
    CHECK(CarEngine_Start(&e,0u,13149u,true,1u)==CAR_RESULT_ACCEPTED);
    CHECK(key && !pulse);
    CHECK(CarEngine_Start(&e,1u,12000u,true,2u)==CAR_RESULT_BUSY);
    const uint32_t startPulseEnd=CAR_KEY_SETTLE_MS+CAR_BUTTON_PULSE_MS;
    CarEngine_Process(&e,CAR_KEY_SETTLE_MS-1u,13149u,true); CHECK(key && !pulse);
    CarEngine_Process(&e,CAR_KEY_SETTLE_MS,13149u,true); CHECK(key && pulse);
    CarEngine_Process(&e,startPulseEnd-1u,14000u,true); CHECK(key && pulse);
    CarEngine_Process(&e,startPulseEnd,14000u,true); CHECK(!pulse && key);
    unsigned eventsBeforeResult=eventCount;
    CarEngine_Process(&e,startPulseEnd+900u,14000u,false);
    CHECK(key && !pulse && eventCount==eventsBeforeResult);
    CarEngine_Process(&e,startPulseEnd+950u,13159u,true);
    CHECK(key && !pulse && eventCount==eventsBeforeResult);
#if CAR_START_VERIFY_SETTLE_MS == 1000u
    CarEngine_Process(&e,startPulseEnd+999u,13160u,true);
    CHECK(key && !pulse && eventCount==eventsBeforeResult);
#endif
    const uint32_t startVerifiedAt=startPulseEnd+1000u;
    CarEngine_Process(&e,startVerifiedAt,13160u,true);
    CHECK(!key && e.autoStop && lastResult==CAR_RESULT_STARTED && eventCount==eventsBeforeResult+1u);
    unsigned count=pulseCount;
    const uint32_t automaticStopAt=startVerifiedAt+900000u;
    CarEngine_Process(&e,automaticStopAt-1u,14000u,true); CHECK(pulseCount==count);
    CarEngine_Process(&e,automaticStopAt,14000u,true); CHECK(pulse && pulseCount==count+1u);
    CarEngine_Process(&e,automaticStopAt+2200u,12000u,true); CHECK(!pulse);
    CarEngine_Process(&e,automaticStopAt+7200u,12000u,true); CHECK(lastResult==CAR_RESULT_STOPPED && !CarEngine_NeedsAwake(&e));
    /* Failed start must always release the key and never arm auto-stop. */
    const uint32_t failedStartAt=930000u;
    const uint32_t failedAt=failedStartAt+startPulseEnd+CAR_START_OBSERVE_MS;
    CHECK(CarEngine_Start(&e,failedStartAt,12000u,true,2u)==CAR_RESULT_ACCEPTED);
    CarEngine_Process(&e,failedStartAt+CAR_KEY_SETTLE_MS,12000u,true);
    CarEngine_Process(&e,failedStartAt+startPulseEnd,12000u,true);
    CarEngine_Process(&e,failedAt-1u,12000u,true); CHECK(key && !pulse);
    CarEngine_Process(&e,failedAt,12000u,true);
    CHECK(!key && !pulse && !e.autoStop && lastResult==CAR_RESULT_START_FAILED);
    /* A timer must not toggle a car that was already stopped manually. */
    e.status=CAR_ENGINE_RUNNING; e.autoStop=true; e.startedAt=0u;
    count=pulseCount; CarEngine_Process(&e,999999u,12000u,true);
    CHECK(!e.autoStop && pulseCount==count);
    /* Single click cancels auto-stop, including when pressed during start. */
    const uint32_t manualTakeoverStartAt=1000000u;
    CarEngine_Start(&e,manualTakeoverStartAt,12000u,true,3u);
    CarEngine_SingleClick(&e);
    CarEngine_Process(&e,manualTakeoverStartAt+CAR_KEY_SETTLE_MS,12000u,true);
    CarEngine_Process(&e,manualTakeoverStartAt+startPulseEnd,12000u,true);
    CarEngine_Process(&e,manualTakeoverStartAt+startPulseEnd+CAR_START_OBSERVE_MS,14000u,true);
    CHECK(e.status==CAR_ENGINE_RUNNING && !e.autoStop && !key);
    CarEngine_DoubleClick(&e,1018000u); CHECK(e.buttonStop);
    CarEngine_SingleClick(&e); CHECK(e.buttonStop); /* same as old firmware */
    CarEngine_Process(&e,1038000u,14000u,true); CHECK(pulse);
    /* Tick rollover and changing an active timeout use unsigned elapsed time. */
    CarEngine_Init(&e,&io,900u); e.status=CAR_ENGINE_RUNNING;
    e.autoStop=true; e.startedAt=UINT32_MAX-1000u;
    CHECK(CarEngine_Remaining(&e,999u)==898u);
    CarEngine_SetTimeout(&e,30u);
    CarEngine_Process(&e,29999u,14000u,true); CHECK(pulse);
    /* Missing voltage at expiry must not produce a toggle. */
    CarEngine_Init(&e,&io,30u); e.status=CAR_ENGINE_RUNNING;
    e.autoStop=true; count=pulseCount;
    CarEngine_Process(&e,30000u,14000u,false);
    CHECK(pulseCount==count && !e.autoStop && lastResult==CAR_RESULT_SENSOR_ERROR);
    /* Running car rejects another start. */
    CarEngine_Process(&e,31000u,14000u,true);
    CHECK(CarEngine_Start(&e,31000u,14000u,true,4u)==CAR_RESULT_ALREADY_RUNNING);
    /* A reading at the running threshold is insufficient if the ADC is invalid. */
    CarEngine_Init(&e,&io,900u); e.status=CAR_ENGINE_STOPPED;
    CHECK(CarEngine_Start(&e,0u,12600u,true,5u)==CAR_RESULT_ACCEPTED);
    CarEngine_Process(&e,CAR_KEY_SETTLE_MS,12600u,true);
    CarEngine_Process(&e,startPulseEnd,12900u,true);
    CarEngine_Process(&e,startPulseEnd+1000u,12900u,false); CHECK(key && !pulse);
    CarEngine_Process(&e,startPulseEnd+CAR_START_OBSERVE_MS,12900u,false);
    CHECK(lastResult==CAR_RESULT_START_FAILED && !e.autoStop && !key && !pulse);
    /* A manually running engine keeps the controller awake through ADC errors. */
    CarEngine_Init(&e,&io,900u);
    CarEngine_SetThresholds(&e,12960u,12950u);
    CarEngine_Process(&e,0u,12949u,true);
    CHECK(e.status==CAR_ENGINE_STOPPED && !CarEngine_NeedsAwake(&e));
    CarEngine_Process(&e,1u,12950u,true);
    CHECK(e.status==CAR_ENGINE_STOPPED);
    CarEngine_Process(&e,2u,12960u,true);
    CHECK(e.status==CAR_ENGINE_RUNNING && CarEngine_NeedsAwake(&e));
    CarEngine_Process(&e,3u,12950u,true);
    CHECK(e.status==CAR_ENGINE_RUNNING);
    CarEngine_Process(&e,4u,0u,false);
    CHECK(e.status==CAR_ENGINE_UNKNOWN && CarEngine_NeedsAwake(&e));
    CarEngine_Process(&e,5u,12960u,true);
    count=pulseCount;
    CHECK(CarEngine_Stop(&e,10u,true)==CAR_RESULT_ACCEPTED);
    CarEngine_Process(&e,10u+CAR_BUTTON_PULSE_MS,13000u,true);
    uint32_t verifyAt=e.phaseAt;
    CarEngine_Process(&e,verifyAt+CAR_STOP_SETTLE_MS,12950u,true);
    CHECK(e.phase==CAR_STOP_VERIFY && !pulse);
    CarEngine_Process(&e,verifyAt+CAR_STOP_VERIFY_MS-1u,12949u,true);
    CHECK(lastResult==CAR_RESULT_STOPPED && !CarEngine_NeedsAwake(&e) && pulseCount==count+1u);
    CarEngine_Process(&e,30000u,15100u,true);
    count=pulseCount;
    CHECK(CarEngine_Stop(&e,30000u,true)==CAR_RESULT_ACCEPTED);
    CarEngine_Process(&e,30000u+CAR_BUTTON_PULSE_MS,15100u,true);
    CarEngine_Process(&e,e.phaseAt+CAR_STOP_VERIFY_MS,15100u,true);
    CHECK(lastResult==CAR_RESULT_STOP_FAILED && CarEngine_NeedsAwake(&e) && pulseCount==count+1u);
    return 0;
}
static int StorageTests(void)
{
    W25Q_HandleTypeDef d={0};
    memset(nor,255,sizeof(nor));
    CHECK(CarStorage_Init(&d)); CHECK(CarStorage_Get()->stopSeconds==900u);
    CarStoredData data=*CarStorage_Get(); data.bootCounter=1u;
    data.runningMv=data.stoppedMv=0u; /* Existing v1 records have zeroed reserved bytes. */
    CHECK(CarStorage_Save(&data));
    CHECK(CarStorage_Init(&d) && CarStorage_Get()->bootCounter==1u);
    CHECK(CarStorage_Get()->runningMv==CAR_DEFAULT_RUNNING_MV && CarStorage_Get()->stoppedMv==CAR_DEFAULT_STOPPED_MV);
    data=*CarStorage_Get(); data.runningMv=12960u; data.stoppedMv=12950u;
    CHECK(CarStorage_Save(&data));
    /* Several rotations, reset after every append; counters/settings survive. */
    for (unsigned i=0;i<180u;++i) {
        data=*CarStorage_Get(); ++data.rootCounter; data.rootInitialized=1u; data.rootSession=0x1234u;
        data.stopSeconds=30u+i;
        CHECK(CarStorage_Save(&data)); CHECK(CarStorage_Init(&d));
        CHECK(CarStorage_Get()->rootCounter==i+1u && CarStorage_Get()->stopSeconds==30u+i);
        CHECK(CarStorage_Get()->runningMv==12960u && CarStorage_Get()->stoppedMv==12950u);
    }
    memcpy(backup,nor,sizeof(nor));
    /* Power cuts at every byte of a record, including partially written commit. */
    for (int cut=0;cut<64;++cut) {
        memcpy(nor,backup,sizeof(nor)); CHECK(CarStorage_Init(&d));
        data=*CarStorage_Get(); data.stopSeconds=600u; data.lastStartRequest=42u; failAfter=cut;
        CHECK(CarStorage_Save(&data) && !CarStorage_IsPersistent()); failAfter=-1;
        CHECK(CarStorage_Get()->lastStartRequest==42u);
        CHECK(CarStorage_Init(&d)); CHECK(CarStorage_Get()->stopSeconds==209u);
        CHECK(CarStorage_Get()->lastStartRequest==0u);
        CHECK(CarStorage_Save(&data)); CHECK(CarStorage_Init(&d));
        CHECK(CarStorage_Get()->stopSeconds==600u && CarStorage_Get()->lastStartRequest==42u);
    }
    /* Same power-cut sweep at rollover: old sector must remain recoverable. */
    memset(nor,255,sizeof(nor)); CHECK(CarStorage_Init(&d));
    data=*CarStorage_Get();
    for (unsigned i=0;i<64u;++i) { ++data.bootCounter; CHECK(CarStorage_Save(&data)); }
    memcpy(backup,nor,sizeof(nor));
    for (int cut=0;cut<64;++cut) {
        memcpy(nor,backup,sizeof(nor)); CHECK(CarStorage_Init(&d));
        data=*CarStorage_Get(); data.bootCounter=65u; failAfter=cut;
        CHECK(CarStorage_Save(&data) && !CarStorage_IsPersistent()); failAfter=-1;
        CHECK(CarStorage_Init(&d)); CHECK(CarStorage_Get()->bootCounter==64u);
    }
    readFail=true; CHECK(!CarStorage_Init(&d)); readFail=false;
    memset(nor,0,sizeof(nor)); CHECK(!CarStorage_Init(&d)); /* no counter reset */
    return 0;
}
static int ProtocolTests(void)
{
    uint8_t keyBytes[16]={1u,2u,3u};
    SecureProtocolContext_t root,car;
    CHECK(SecureProtocol_Init(&root,1u,0x101u,keyBytes)==SECURE_PROTOCOL_OK);
    CHECK(SecureProtocol_Init(&car,3u,0x202u,keyBytes)==SECURE_PROTOCOL_OK);
    CHECK(SecureProtocol_AddPeer(&car,1u,keyBytes)==SECURE_PROTOCOL_OK);
    CHECK(SecureProtocol_AddPeer(&root,3u,keyBytes)==SECURE_PROTOCOL_OK);
    uint8_t frame[32],tampered[32],length=0u,out[11],outLen=0u,source=0u;
    SecureMessageType_t type;
    const uint8_t start[10]={0,0,2,2,0,1,0,0,0,1};
    CHECK(SecureProtocol_CreateFrame(&root,3u,MESSAGE_TYPE_CAR_START,start,10u,frame,32u,&length)==SECURE_PROTOCOL_OK);
    memcpy(tampered,frame,length); tampered[13]^=1u;
    CHECK(SecureProtocol_ProcessFrame(&car,tampered,length,&type,out,sizeof(out),&outLen,&source)==SECURE_PROTOCOL_AUTHENTICATION_FAILED);
    CHECK(SecureProtocol_ProcessFrame(&car,frame,length,&type,out,sizeof(out),&outLen,&source)==SECURE_PROTOCOL_OK);
    CHECK(source==1u && type==MESSAGE_TYPE_CAR_START && outLen==10u && !memcmp(out,start,10u));
    CHECK(SecureProtocol_ProcessFrame(&car,frame,length,&type,out,sizeof(out),&outLen,&source)==SECURE_PROTOCOL_REPLAY_DETECTED);
    uint32_t session=car.peers[0].acceptedRxSessionId,counter=car.peers[0].lastAcceptedRxCounter;
    CHECK(SecureProtocol_Init(&car,3u,0x302u,keyBytes)==SECURE_PROTOCOL_OK);
    CHECK(SecureProtocol_AddPeer(&car,1u,keyBytes)==SECURE_PROTOCOL_OK);
    CHECK(SecureProtocol_SeedPeerRxState(&car,1u,session,counter,true)==SECURE_PROTOCOL_OK);
    CHECK(SecureProtocol_ProcessFrame(&car,frame,length,&type,out,sizeof(out),&outLen,&source)==SECURE_PROTOCOL_REPLAY_DETECTED);
    CHECK(SecureProtocol_Init(&root,1u,0x201u,keyBytes)==SECURE_PROTOCOL_OK);
    CHECK(SecureProtocol_AddPeer(&root,3u,keyBytes)==SECURE_PROTOCOL_OK);
    CHECK(SecureProtocol_CreateFrame(&root,3u,MESSAGE_TYPE_CAR_START,start,10u,frame,32u,&length)==SECURE_PROTOCOL_OK);
    CHECK(SecureProtocol_ProcessFrame(&car,frame,length,&type,out,sizeof(out),&outLen,&source)==SECURE_PROTOCOL_OK);
    uint8_t timedStart[11];
    Car_Put32(timedStart,0x302u); Car_Put16(timedStart+4,1u); Car_Put32(timedStart+6,6u);
    timedStart[10]=10u;
    CHECK(SecureProtocol_CreateFrame(&root,3u,MESSAGE_TYPE_CAR_START,timedStart,sizeof(timedStart),
                                     frame,sizeof(frame),&length)==SECURE_PROTOCOL_OK && length==sizeof(frame));
    CHECK(SecureProtocol_ProcessFrame(&car,frame,length,&type,out,sizeof(out),&outLen,&source)==SECURE_PROTOCOL_OK);
    CHECK(type==MESSAGE_TYPE_CAR_START && outLen==sizeof(timedStart) && !memcmp(out,timedStart,sizeof(timedStart)));
    /* Correlated STOP and its session-tagged RESULT each fit in one frame. */
    uint8_t stop[10], result[10]={CAR_MSG_STOP,CAR_RESULT_STOPPED};
    Car_Put32(stop,0x302u); Car_Put16(stop+4,1u); Car_Put32(stop+6,7u);
    CHECK(SecureProtocol_CreateFrame(&root,3u,MESSAGE_TYPE_CAR_STOP,stop,sizeof(stop),frame,sizeof(frame),&length)==SECURE_PROTOCOL_OK);
    CHECK(SecureProtocol_ProcessFrame(&car,frame,length,&type,out,sizeof(out),&outLen,&source)==SECURE_PROTOCOL_OK);
    CHECK(type==MESSAGE_TYPE_CAR_STOP && outLen==sizeof(stop) && !memcmp(out,stop,sizeof(stop)));
    Car_Put32(result+2,Car_Get32(out+6)); Car_Put32(result+6,0x201u);
    CHECK(SecureProtocol_CreateFrame(&car,1u,MESSAGE_TYPE_CAR_RESULT,result,sizeof(result),frame,sizeof(frame),&length)==SECURE_PROTOCOL_OK);
    CHECK(SecureProtocol_ProcessFrame(&root,frame,length,&type,out,sizeof(out),&outLen,&source)==SECURE_PROTOCOL_OK);
    CHECK(type==MESSAGE_TYPE_CAR_RESULT && outLen==sizeof(result) && !memcmp(out,result,sizeof(result)));
    return 0;
}

uint32_t HAL_GetUIDw0(void) { return 1u; }
uint32_t HAL_GetUIDw1(void) { return 2u; }
uint32_t HAL_GetUIDw2(void) { return 3u; }

static int SecureFallbackTests(void)
{
    const uint8_t keyBytes[16]={1u,2u,3u};
    W25Q_HandleTypeDef flash={0};
    SecureCommunication_t car, rebooted;
    SecureProtocolContext_t root;
    uint8_t frame[32], out[11], frameLength=0u, source=0u;
    uint16_t outLength=0u;
    SecureMessageType_t type;

    memset(nor,255,sizeof(nor));
    CHECK(CarStorage_Init(&flash));
    writeFailures=1u;
    CHECK(SecureCommunication_Init(&car,3u,keyBytes));
    CHECK(CarStorage_IsPersistent() && !writeFailures);
    CHECK(SecureCommunication_AuthorizePeer(&car,1u,keyBytes));
    uint32_t session=car.localSessionId;
    CHECK(SecureProtocol_Init(&root,1u,0x101u,keyBytes)==SECURE_PROTOCOL_OK);
    CHECK(SecureProtocol_AddPeer(&root,3u,keyBytes)==SECURE_PROTOCOL_OK);

    writeFailures=2u;
    CHECK(SecureProtocol_CreateFrame(&root,3u,MESSAGE_TYPE_CAR_GET_STATUS,NULL,0u,
        frame,sizeof(frame),&frameLength)==SECURE_PROTOCOL_OK);
    CHECK(SecureCommunication_ProcessFrame(&car,frame,frameLength,&type,out,sizeof(out),&outLength,&source)==SECURE_TRANSPORT_OK);
    CHECK(!writeFailures && !CarStorage_IsPersistent() && car.localSessionId==session);
    CHECK(type==MESSAGE_TYPE_CAR_GET_STATUS && source==1u);
    unsigned accesses=flashAccesses;
    uint32_t receiveCounter=CarStorage_Get()->rootCounter;

    CHECK(SecureCommunication_ProcessFrame(&car,frame,frameLength,&type,out,sizeof(out),&outLength,&source)==SECURE_TRANSPORT_PROTOCOL_ERROR);
    CHECK(SecureCommunication_GetLastProtocolStatus(&car)==SECURE_PROTOCOL_REPLAY_DETECTED);
    CHECK(SecureProtocol_CreateFrame(&root,3u,MESSAGE_TYPE_CAR_GET_STATUS,NULL,0u,
        frame,sizeof(frame),&frameLength)==SECURE_PROTOCOL_OK);
    CHECK(SecureCommunication_ProcessFrame(&car,frame,frameLength,&type,out,sizeof(out),&outLength,&source)==SECURE_TRANSPORT_OK);
    CHECK(CarStorage_Get()->rootCounter==receiveCounter+1u && flashAccesses==accesses);

    CHECK(SecureProtocol_Init(&root,1u,0x201u,keyBytes)==SECURE_PROTOCOL_OK);
    CHECK(SecureProtocol_AddPeer(&root,3u,keyBytes)==SECURE_PROTOCOL_OK);
    CHECK(SecureProtocol_CreateFrame(&root,3u,MESSAGE_TYPE_CAR_GET_STATUS,NULL,0u,
        frame,sizeof(frame),&frameLength)==SECURE_PROTOCOL_OK);
    CHECK(SecureCommunication_ProcessFrame(&car,frame,frameLength,&type,out,sizeof(out),&outLength,&source)==SECURE_TRANSPORT_OK);
    CHECK(CarStorage_Get()->rootSession==0x201u && flashAccesses==accesses);

    CHECK(CarStorage_Init(&flash));
    CarStoredData settings=*CarStorage_Get();
    settings.bootCounter=41u;
    settings.stopSeconds=1200u;
    CHECK(CarStorage_Save(&settings));
    writeFailures=2u;
    CHECK(SecureCommunication_Init(&rebooted,3u,keyBytes));
    CHECK(!writeFailures && !CarStorage_IsPersistent());
    CHECK(CarStorage_Get()->stopSeconds==CAR_DEFAULT_STOP_SECONDS);
    CHECK(CarStorage_Get()->bootCounter==1u);

    accesses=flashAccesses;
    CHECK(CarStorage_Init(NULL));
    CHECK(SecureCommunication_Init(&rebooted,3u,keyBytes));
    CHECK(SecureProtocol_GetSessionGeneration(rebooted.localSessionId)==1u);
    CHECK(SecureCommunication_AuthorizePeer(&rebooted,1u,keyBytes));
    CHECK(flashAccesses==accesses);

    settings=*CarStorage_Get();
    settings.runningMv=13330u; settings.stoppedMv=13320u;
    CHECK(CarStorage_Save(&settings) && !CarStorage_IsPersistent());
    CHECK(CarStorage_Get()->runningMv==13330u && CarStorage_Get()->stoppedMv==13320u);
    CHECK(flashAccesses==accesses);

    const uint8_t telemetry[]={1u};
    CHECK(SecureProtocol_CreateFrame(&rebooted.protocol,1u,MESSAGE_TYPE_CAR_TELEMETRY,
        telemetry,sizeof(telemetry),frame,sizeof(frame),&frameLength)==SECURE_PROTOCOL_OK);
    CHECK(SecureProtocol_SeedPeerRxState(&root,3u,0x2900u,0u,true)==SECURE_PROTOCOL_OK);
    uint8_t plainLength=0u;
    CHECK(SecureProtocol_ProcessFrame(&root,frame,frameLength,&type,out,sizeof(out),&plainLength,&source)==SECURE_PROTOCOL_SESSION_REJECTED);
    CHECK(SecureProtocol_Init(&root,1u,0x301u,keyBytes)==SECURE_PROTOCOL_OK);
    CHECK(SecureProtocol_AddPeer(&root,3u,keyBytes)==SECURE_PROTOCOL_OK);
    CHECK(SecureProtocol_ProcessFrame(&root,frame,frameLength,&type,out,sizeof(out),&plainLength,&source)==SECURE_PROTOCOL_OK);
    CHECK(type==MESSAGE_TYPE_CAR_TELEMETRY && source==3u && plainLength==sizeof(telemetry));
    CHECK(CarStorage_Init(NULL) && flashAccesses==accesses);
    CHECK(CarStorage_Get()->runningMv==CAR_DEFAULT_RUNNING_MV &&
          CarStorage_Get()->stoppedMv==CAR_DEFAULT_STOPPED_MV);
    return 0;
}
volatile uint32_t test_stage;
int SensorTests(void);
int RadioTests(void);
int ButtonTests(void);
int StartRequestTests(W25Q_HandleTypeDef *device);
int CarWindowTrafficTests(void);
int test_main(void)
{
    int r;
    test_stage=1u; r=EngineTests(); if(r) return r;
    test_stage=2u; r=StorageTests(); if(r) return r;
    test_stage=3u; r=ProtocolTests(); if(r) return r;
    test_stage=4u; r=SensorTests(); if(r) return r;
    test_stage=5u; r=RadioTests(); if(r) return r;
    test_stage=6u; r=ButtonTests(); if(r) return r;
    W25Q_HandleTypeDef device={0};
    memset(nor,255,sizeof(nor));
    test_stage=7u; r=StartRequestTests(&device); if(r) return r;
    test_stage=8u; r=SecureFallbackTests(); if(r) return r;
    test_stage=9u; r=CarWindowTrafficTests(); if(r) return r;
    test_stage=10u;
    return 0;
}
