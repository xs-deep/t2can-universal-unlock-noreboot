#pragma once
// T2CAN port of P4CAN v3.35.3 lighting features.
// Only AP Forced High Beam and Dynamic Brake Light are instantiated.
// Outputs use physical BODY = CAN A (MCP2515). Supported only on the
// Standard Model 3/Y Body + Chassis topology (CAN A = BODY, CAN B = CHASSIS).
#include "lighting_reference_pure.h"
#include "../auto_blinker_pure.h"
#include "../tesla_can_fields_pure.h"

enum : uint8_t {
  LIGHTING_BUS_BODY = 0,
  LIGHTING_BUS_CHASSIS = 1,
};
enum : uint8_t {
  LIGHTING_STALK_NONE = 0,
  LIGHTING_STALK_AP1 = 1,
  LIGHTING_STALK_STROBE = 2,
  LIGHTING_STALK_STROBE_REL = 3,
};
// Reserve the CAN TX barrier to the 0x331 no-reboot replay for the first
// minute after each power-up. Lighting neither observes nor transmits during
// this protection window, so it cannot compete for the barrier or CAN A CPU.
static constexpr uint32_t LIGHTING_BOOT_EXCLUSIVE_MS = 60000u;
static constexpr uint32_t LIGHTING_DRIVE_GEAR_FRESH_MS = 500u;

struct LightingGearSnapshot {
  uint8_t raw=TESLA_GEAR_INVALID;
  uint32_t ms=0;
};

struct LightingTemplate {
  bool valid=false, sent=false;
  uint32_t ms=0, sentMs=0;
  uint8_t data[8]={}, last[8]={}, counter=0;
};
struct LightingRuntime {
  uint32_t epoch=0;
  LightingTemplate stalk, body;
  LightingAp1RunPure run={};
  LightingAp1PushPure train={};
  LightingDynHighPure dynamic={};
  LightingHs2Pure hs2={};
  LightingHsTriplePullPure hsGesture={};
  LightingBrakeSignalPure brake[2]={};
  bool brakeSeen[2]={}; uint32_t brakeMs[2]={};
  uint8_t prevPush=0, prevPull=0, beam5=0, beamD4=0, beam6=3;
  uint32_t carPushMs=0, beam5Ms=0, beam6Ms=0;
  bool dynSent=false, strobeReleaseNeeded=false, lastStrobePullSent=false;
  uint32_t lastBodyAttempt=0, lastStalkAttempt=0;
};
static portMUX_TYPE lightingSettingsMux=portMUX_INITIALIZER_UNLOCKED;
static LightingRuntime lightingState;
static bool lightingPermission=false;
static uint8_t lightingBrakeMode=0;
static bool lightingStrobeGesture=false;
static uint32_t lightingTxOk=0,lightingTxFail=0,lightingTxSkip=0;
static uint32_t lightingLastServiceMs=0;

static inline bool lightingSupported() {
  return activeCanAIsBody() && activeCanBIsChassis();
}

static inline uint32_t lightingBootExclusiveLeftMs(uint32_t now) {
  const uint32_t elapsed=(uint32_t)(now-(uint32_t)bootTime);
  return elapsed<LIGHTING_BOOT_EXCLUSIVE_MS?LIGHTING_BOOT_EXCLUSIVE_MS-elapsed:0u;
}

static LightingGearSnapshot lightingGearSnapshot(){
  LightingGearSnapshot out={};
  portENTER_CRITICAL(&stateMux);
  out.raw=gear118Raw;out.ms=gear118Ms;
  portEXIT_CRITICAL(&stateMux);
  return out;
}

static inline bool lightingDriveGearFresh(const LightingGearSnapshot &gear,uint32_t now){
  return gear.raw==TESLA_GEAR_D&&gear.ms!=0u&&
    (uint32_t)(now-gear.ms)<=LIGHTING_DRIVE_GEAR_FRESH_MS;
}

static bool lightingDriveGearFresh(uint32_t now){
  return lightingDriveGearFresh(lightingGearSnapshot(),now);
}

static void lightingResetRuntimeForNonDrive(){
  portENTER_CRITICAL(&lightingSettingsMux);
  const uint32_t epoch=lightingState.epoch;
  lightingState=LightingRuntime{};
  lightingState.epoch=epoch;
  portEXIT_CRITICAL(&lightingSettingsMux);
}

// Read-only mirror of the 0x331 replay send gate. When no-reboot is armed and
// able to transmit, lighting yields before touching the shared TX barrier.
// This never mutates EAP state; the no-reboot state machine remains owned by
// eap_norestart.h and its CAN B task.
static bool lightingEapReplayPriorityActive(uint32_t now) {
  if(!eapNrEnabled||!eapNrPrereq()||!eapNrWindowOpenAt(now))return false;
  if(!eapNrFrameValid||eapNrFrameLen==0u)return false;
  if(!twaiReady||canTxAdministrativeHold||canUsbPassive()||!eapNrBusAlive(now))return false;
  const uint32_t stockAge=eapNrStockMs?(uint32_t)(now-eapNrStockMs):0xFFFFFFFFu;
  return !(stockAge<EAP_NR_STOCK_QUIET_MS&&eapNrLastEchoOk);
}

// True only while at least one lighting feature needs observation/service or
// owes a release frame. With every option OFF, lighting never reads CAN state
// or touches canTxBarrierMutex.
static bool lightingHasWork(){
  portENTER_CRITICAL(&lightingSettingsMux);
  const bool work=lightingPermission||lightingBrakeMode!=0u||lightingStrobeGesture||
    lightingState.hs2.armed||lightingState.strobeReleaseNeeded||
    lightingState.dynamic.requested||lightingState.dynSent;
  portEXIT_CRITICAL(&lightingSettingsMux);
  return work;
}

static bool lightingApSnapshot(uint32_t now) {
  portENTER_CRITICAL(&stateMux);
  const bool ap=gateAPActive, valid=dasAutopilotStateValid;
  const uint8_t state=dasAutopilotState4;
  const uint32_t ms=lastDASStatusMillis;
  portEXIT_CRITICAL(&stateMux);
  // No reference harness exception: missing DAS data always closes the gate.
  return valid && ms!=0u && lightingApGateActivePure(ap,valid,state,ms,now);
}
static void lightingSettingsLoad(){
  Preferences p;uint32_t raw=0;
  if(p.begin("features",true)){raw=p.getUInt("lighting",0);p.end();}
  if((raw&~0x10Fu)==0u&&(raw&0x100u)&&((raw>>1)&3u)<=2u){lightingPermission=(raw&1u)!=0;lightingBrakeMode=(raw>>1)&3u;lightingStrobeGesture=(raw&0x08u)!=0;}
}
static bool lightingSettingsSave(bool permission,uint8_t brakeMode,bool strobeGesture){
  if(brakeMode>2u||!lightingSupported())return false;
  // Do not take canTxBarrierMutex here: NVS save must never delay CAN TX
  // (including R79 echo and the 0x331 no-reboot replay).
  Preferences p;bool saved=false;
  if(p.begin("features",false)){const uint32_t value=0x100u|(permission?1u:0u)|(uint32_t(brakeMode)<<1)|(strobeGesture?0x08u:0u);saved=p.putUInt("lighting",value)==sizeof(uint32_t)&&p.getUInt("lighting",0)==value;p.end();}
  if(saved){portENTER_CRITICAL(&lightingSettingsMux);if(permission!=lightingPermission||!permission){lightingState.run={};lightingState.train={};}if(brakeMode!=lightingBrakeMode)lightingDynHighResetPure(lightingState.dynamic);if(!strobeGesture&&lightingStrobeGesture)lightingHsTriplePullResetPure(lightingState.hsGesture);lightingPermission=permission;lightingBrakeMode=brakeMode;lightingStrobeGesture=strobeGesture;portEXIT_CRITICAL(&lightingSettingsMux);}
  return saved;
}
// Session-only immediate high-beam strobe toggle (never persisted, never auto-starts).
static bool lightingSetStrobeActive(bool active){
  if(!lightingSupported()||activeTurnSignalVariant!=TURN_SIGNAL_STALK)return false;
  const uint32_t now=(uint32_t)millis();
  if(active&&!lightingDriveGearFresh(now))return false;
  portENTER_CRITICAL(&lightingSettingsMux);
  if(active){lightingHs2ArmPure(lightingState.hs2,now?now:1u);lightingState.strobeReleaseNeeded=false;}
  else{if(lightingState.hs2.armed&&lightingState.hs2.pull)lightingState.strobeReleaseNeeded=true;lightingHs2DisarmPure(lightingState.hs2);}
  portEXIT_CRITICAL(&lightingSettingsMux);
  return true;
}
static void lightingObserve(uint8_t bus,uint32_t id,uint8_t dlc,const uint8_t *data,uint32_t epoch,uint32_t ms){
  if(!lightingSupported()||lightingBootExclusiveLeftMs(ms)!=0u)return;
  if(!data||dlc>8u||id>0x7ffu||epoch==0u)return;
  if(bus==LIGHTING_BUS_CHASSIS){
    if(!((id==0x145u&&dlc==8u)||(id==0x39du&&dlc==5u)))return;
  }else if(bus==LIGHTING_BUS_BODY){
    if(id!=0x3f5u&&id!=0x3f6u&&id!=0x249u&&id!=0x3e9u)return;
  }else return;
  if(!lightingHasWork()||!lightingDriveGearFresh(ms)||lightingEapReplayPriorityActive(ms))return;
  const bool ap=lightingApSnapshot(ms);
  portENTER_CRITICAL(&lightingSettingsMux);
  if(lightingState.epoch!=epoch){lightingState=LightingRuntime{};lightingState.epoch=epoch;}
  auto &s=lightingState;
  if(bus==LIGHTING_BUS_CHASSIS){
    const uint8_t i=id==0x145u?0u:1u;
    s.brake[i]=i==0?lightingDecodeBrake145Pure(data,dlc):lightingDecodeBrake39DPure(data,dlc);s.brakeMs[i]=ms;s.brakeSeen[i]=true;
  }
  if(bus==LIGHTING_BUS_BODY){
    if(id==0x3f5u&&dlc>=5u){s.beam5=lightingHighBeamControlStatePure(data);s.beamD4=data[4];s.beam5Ms=ms;}
    if(id==0x3f6u&&dlc>=1u){s.beam6=lightingHighBeamLeftStatusPure(data);s.beam6Ms=ms;}
    if((id==0x249u&&dlc==4u)||(id==0x3e9u&&dlc==8u)){
      auto &t=id==0x249u?s.stalk:s.body;
      const bool stalk=id==0x249u;
      const bool echo=t.sent&&uint32_t(ms-t.sentMs)<(stalk?700u:200u)&&
        (stalk?((data[1]&0xf0u)==(t.last[1]&0xf0u)&&memcmp(data+2,t.last+2,2)==0):memcmp(data,t.last,6)==0);
      const bool checksum=stalk?data[0]==leftStalkChecksumPure(data,data[1]&15u):data[7]==teslaAdditiveChecksumPure(0x3e9u,data);
      if(!echo&&checksum){
        t.valid=true;t.ms=ms;memcpy(t.data,data,dlc);
        if(!stalk||(s.train.left==0&&!s.hs2.armed&&!s.strobeReleaseNeeded))t.counter=stalk?(data[1]&15u):(data[6]>>4);
        if(stalk){
          const uint8_t dir=(data[1]>>4)&3u;
          const bool quiet=!t.sent||uint32_t(ms-t.sentMs)>=LIGHTING_AP1_TX_QUIET_MS;
          lightingAp1RunStepPure(s.run,lightingPermission&&ap&&activeTurnSignalVariant==TURN_SIGNAL_STALK,dir==2u&&s.prevPush!=2u,quiet,ms);
          s.prevPush=dir;if(dir==2u)s.carPushMs=ms;
          if(lightingStrobeGesture&&activeTurnSignalVariant==TURN_SIGNAL_STALK&&(quiet||s.hs2.armed)){
            const bool pullEdge=(dir==LIGHTING_249_HIGH_BEAM_PULL&&s.prevPull!=LIGHTING_249_HIGH_BEAM_PULL);
            const int8_t act=lightingHsGestureFeedPure(s.hsGesture,ms,pullEdge,s.hs2.armed,s.hs2.armedAtMs);
            if(act==LIGHTING_HS_ACTION_ARM){lightingHs2ArmAtPure(s.hs2,ms);s.strobeReleaseNeeded=false;}
            else if(act==LIGHTING_HS_ACTION_DISARM){if(s.hs2.pull)s.strobeReleaseNeeded=true;lightingHs2DisarmPure(s.hs2);}
          }
          s.prevPull=dir;
        }
      }
    }
  }
  portEXIT_CRITICAL(&lightingSettingsMux);
}

// Called from the CAN A task service stage (core 1, priority 5). Running here
// (same task as BODY RX handling, higher priority than CAN B) guarantees that
// lighting never holds a TX barrier while CAN B processes a 0x3FD echo, so it
// cannot cause R79 fast-echo TX failures. The first minute after boot is
// reserved exclusively to the 0x331 no-reboot replay; lighting does not touch
// the shared TX barrier during that protection window. Afterwards lighting
// explicitly yields whenever the 0x331 replay has priority, and all-OFF skips
// the barrier entirely. Lighting is active only in a freshly confirmed D gear;
// P/N/R or stale gear clears pending lighting work before the TX barrier.
static void lightingService(){
  if(!lightingSupported())return;
  const uint32_t now=(uint32_t)millis();
  if(lightingBootExclusiveLeftMs(now)!=0u)return;
  if(lightingLastServiceMs!=0u&&(uint32_t)(now-lightingLastServiceMs)<5u)return;
  lightingLastServiceMs=now?now:1u;
  if(!lightingHasWork())return;
  const LightingGearSnapshot gearSnap=lightingGearSnapshot();
  if(!lightingDriveGearFresh(gearSnap,now)){
    lightingResetRuntimeForNonDrive();
    return;
  }
  if(lightingEapReplayPriorityActive(now))return;
  const uint32_t epoch=canTxEpochSnapshot();
  if(epoch==0u)return;  // barrier busy: transient, do not reset state or count a failure
  const bool transport=epoch!=0u&&!canTxAdministrativeHold&&!canUsbPassive()&&mcpReady&&twaiReady;
  const bool ap=lightingApSnapshot(now);
  portENTER_CRITICAL(&nagCtxMux);
  const bool speedValid=nagCtx.vehicleSpeedValid&&uint32_t(now-nagCtx.lastVehicleSpeedMs)<=500u;
  const int32_t speed=nagPartySpeedKphX100Pure(nagCtx.vehicleSpeedRaw);
  portEXIT_CRITICAL(&nagCtxMux);
  portENTER_CRITICAL(&blinkAMux);
  const bool blinkerBusy=activeTurn!=STALK_IDLE||blinkerTxRequestState.pendingDir!=0u;
  portEXIT_CRITICAL(&blinkAMux);
  struct can_frame out={};bool send=false,stalkSend=false;uint8_t counter=0,stalkTxKind=LIGHTING_STALK_NONE;bool requested=false,lastStrobePull=false;
  portENTER_CRITICAL(&lightingSettingsMux);
  auto &s=lightingState;
  if(s.epoch!=epoch){s=LightingRuntime{};s.epoch=epoch;}
  if(!transport){s.run={};s.train={};s.dynamic={};s.dynSent=false;lightingHs2ResetPure(s.hs2);s.strobeReleaseNeeded=false;s.lastStrobePullSent=false;}
  else {
    lightingAp1RunStepPure(s.run,lightingPermission&&ap&&activeTurnSignalVariant==TURN_SIGNAL_STALK,false,true,now);
    const bool beam=lightingPermission&&ap&&s.run.running;
    LightingBrakeSignalPure a={},b={};
    if(s.brakeSeen[0]&&uint32_t(now-s.brakeMs[0])<=300u)a=s.brake[0];
    if(s.brakeSeen[1]&&uint32_t(now-s.brakeMs[1])<=300u)b=s.brake[1];
    const auto brake=lightingMergeBrakePure(a,b);
    lightingDynHighStepPure(s.dynamic,speedValid?lightingBrakeMode:0u,brake.brake,brake.hard,gearSnap.raw,speedValid?speed:0);
    requested=s.dynamic.requested;
    bool fresh=false,lit=false,cancel=false;
    lightingBeamReportPure(now,s.beam6Ms,s.beam6,s.beam5Ms,s.beam5,fresh,lit,cancel,s.beamD4,s.beam5Ms!=0u);
    LightingAp1TopupEventPure event={};
    bool train=false;
    if(!beam)lightingAp1PushResetPure(s.train);
    else if(fresh||s.train.left!=0u)train=lightingAp1TopupDuePure(s.train,beam,fresh,lit,s.carPushMs!=0u&&uint32_t(now-s.carPushMs)<120u,s.carPushMs,now,LIGHTING_TOPUP_PROFILE_RETRY,&event);
    // High-beam strobe ("脉冲远光"): holds 0x249 PULL and flips to release
    // every 70 ms. It owns the 0x249 writer while active, with one release frame
    // owed after disarm. Normal blinkers always win.
    const bool isStalkCar=(activeTurnSignalVariant==TURN_SIGNAL_STALK);
    const bool strobeActive=s.hs2.armed&&isStalkCar;
    const bool strobeOwns=strobeActive||s.strobeReleaseNeeded;
    const bool stalkFresh=!blinkerBusy&&s.stalk.valid&&uint32_t(now-s.stalk.ms)<=300u&&(s.stalk.data[2]&15u)==0u;
    if(strobeOwns){
      if(stalkFresh){
        if(!strobeActive&&s.strobeReleaseNeeded){
          if(uint32_t(now-s.lastStalkAttempt)>=10u){
            send=stalkSend=true;stalkTxKind=LIGHTING_STALK_STROBE_REL;
            out.can_id=0x249u;out.can_dlc=4;memcpy(out.data,s.stalk.data,4);
            counter=(s.stalk.counter+1u)&15u;out.data[1]=(out.data[1]&0xc0u)|counter;
            out.data[0]=leftStalkChecksumPure(out.data,counter);s.lastStalkAttempt=now;
          }
        }else if(strobeActive){
          const bool pullLevel=lightingHs2LevelPure(s.hs2,now);
          if(pullLevel!=s.lastStrobePullSent||uint32_t(now-s.lastStalkAttempt)>=20u){
            send=stalkSend=true;stalkTxKind=LIGHTING_STALK_STROBE;lastStrobePull=pullLevel;
            out.can_id=0x249u;out.can_dlc=4;memcpy(out.data,s.stalk.data,4);
            counter=(s.stalk.counter+1u)&15u;out.data[1]=(out.data[1]&0xc0u)|(pullLevel?LIGHTING_249_PULL_BIT:0u)|counter;
            out.data[0]=leftStalkChecksumPure(out.data,counter);s.lastStalkAttempt=now;
          }
        }
      }
    }else if(train&&stalkFresh&&uint32_t(now-s.lastStalkAttempt)>=10u&&((s.stalk.data[1]>>4)&3u)==0u){
      // Own four-frame train yields to normal blinker work; never replace a real stalk action.
      stalkSend=send=true;stalkTxKind=LIGHTING_STALK_AP1;out.can_id=0x249u;out.can_dlc=4;memcpy(out.data,s.stalk.data,4);
      counter=(s.stalk.counter+1u)&15u;out.data[1]=(out.data[1]&0xc0u)|0x20u|counter;
      out.data[0]=leftStalkChecksumPure(out.data,counter);s.lastStalkAttempt=now;
    }
    if(!send&&s.body.valid&&uint32_t(now-s.body.ms)<=1500u&&uint32_t(now-s.lastBodyAttempt)>=20u&&(beam||requested||s.dynSent)){
      send=true;out.can_id=0x3e9u;out.can_dlc=8;memcpy(out.data,s.body.data,8);
      // Preserve the car's brake request and all unrelated bits. No beam write on stop.
      if(requested)lightingApplyDynamicBrakePure(out.data,true);
      if(beam)lightingApplyApForcedHighBeamPure(out.data,true,true);
      counter=(s.body.counter+1u)&15u;out.data[6]=(out.data[6]&15u)|(counter<<4);
      out.data[7]=teslaAdditiveChecksumPure(0x3e9u,out.data);s.lastBodyAttempt=now;
    }
  }
  portEXIT_CRITICAL(&lightingSettingsMux);
  if(send){
    MCP2515::ERROR err=MCP2515::ERROR_FAIL;
    McpTxResultReason reason=MCP_TX_INVALID_MSG;
    const bool attempted=canTxMcpSend(&out,epoch,err,&reason);
    portENTER_CRITICAL(&lightingSettingsMux);
    if(attempted&&err==MCP2515::ERROR_OK){
      lightingTxOk++;auto &t=stalkSend?s.stalk:s.body;t.counter=counter;t.sent=true;t.sentMs=now;memcpy(t.last,out.data,out.can_dlc);
      if(stalkTxKind==LIGHTING_STALK_STROBE)s.lastStrobePullSent=lastStrobePull;
      else if(stalkTxKind==LIGHTING_STALK_STROBE_REL)s.strobeReleaseNeeded=false;
      else if(stalkTxKind==LIGHTING_STALK_AP1)lightingAp1PushSentPure(s.train);
      else if(!stalkSend)s.dynSent=requested;
    }else if(attempted){
      lightingTxFail++;
    }else{
      // Barrier busy / stale epoch / fresh mask: transient gate, NOT a TX failure.
      if(lightingTxSkip!=0xFFFFFFFFu)lightingTxSkip++;
    }
    portEXIT_CRITICAL(&lightingSettingsMux);
  }
}
