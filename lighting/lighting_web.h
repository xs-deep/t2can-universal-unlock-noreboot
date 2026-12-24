#pragma once
static void httpLightingStats(){
  portENTER_CRITICAL(&lightingSettingsMux);
  const bool permission=lightingPermission,running=lightingState.run.running;
  const bool strobeGesture=lightingStrobeGesture,strobeActive=lightingState.hs2.armed;
  const uint8_t brakeMode=lightingBrakeMode;
  const uint32_t ok=lightingTxOk,fail=lightingTxFail,skip=lightingTxSkip;
  portEXIT_CRITICAL(&lightingSettingsMux);
  const bool supported=lightingSupported();
  const uint32_t now=(uint32_t)millis();
  const uint32_t bootExclusiveLeftMs=lightingBootExclusiveLeftMs(now);
  const bool driveReady=supported&&lightingDriveGearFresh(now);
  const bool apActive=supported?lightingApSnapshot(now):false;
  String json;JsonWriterArduino jw(json);jw.boolean("ok",true);jw.boolean("supported",supported);jw.boolean("apForcedHighBeam",permission);
  jw.u32("dynamicBrakeMode",brakeMode);jw.boolean("running",running);jw.boolean("apActive",apActive);
  jw.boolean("strobeGesture",strobeGesture);jw.boolean("strobeActive",strobeActive);
  jw.boolean("bootExclusive",bootExclusiveLeftMs!=0u);jw.u32("bootExclusiveLeftMs",bootExclusiveLeftMs);
  jw.boolean("driveReady",driveReady);
  jw.boolean("stalkSupported",activeTurnSignalVariant==TURN_SIGNAL_STALK);jw.u32("txOk",ok);jw.u32("txFail",fail);jw.u32("txSkip",skip);
  jw.finish();server.send(200,"application/json",json);
}
static void httpLightingUpdate(){
  if(!lightingSupported()){server.send(409,"application/json","{\"error\":\"unsupported-profile\"}");return;}
  portENTER_CRITICAL(&lightingSettingsMux);
  bool permission=lightingPermission;
  uint8_t mode=lightingBrakeMode;
  bool strobeGesture=lightingStrobeGesture;
  portEXIT_CRITICAL(&lightingSettingsMux);
  const bool hasAp=server.hasArg("apForcedHighBeam");
  const bool hasBrake=server.hasArg("dynamicBrakeMode");
  const bool hasGesture=server.hasArg("strobeGesture");
  const bool hasActive=server.hasArg("strobeActive");
  if(!hasAp&&!hasBrake&&!hasGesture&&!hasActive){server.send(400,"application/json","{\"error\":\"no-setting\"}");return;}
  if(hasAp&&!httpBoolArg("apForcedHighBeam",permission)){server.send(400,"application/json","{\"error\":\"invalid-permission\"}");return;}
  if(hasBrake){
    const String value=server.arg("dynamicBrakeMode");
    if(value!="0"&&value!="1"&&value!="2"){server.send(400,"application/json","{\"error\":\"invalid-brake-mode\"}");return;}
    mode=(uint8_t)value.toInt();
  }
  if(hasGesture&&!httpBoolArg("strobeGesture",strobeGesture)){server.send(400,"application/json","{\"error\":\"invalid-strobe-gesture\"}");return;}
  bool strobeActive=false;
  if(hasActive&&!httpBoolArg("strobeActive",strobeActive)){server.send(400,"application/json","{\"error\":\"invalid-strobe-active\"}");return;}
  if((hasAp&&permission||hasGesture&&strobeGesture||hasActive&&strobeActive)&&activeTurnSignalVariant!=TURN_SIGNAL_STALK){server.send(409,"application/json","{\"error\":\"stalk-required\"}");return;}
  if(hasActive&&strobeActive&&!lightingDriveGearFresh((uint32_t)millis())){server.send(409,"application/json","{\"error\":\"drive-required\"}");return;}
  if(hasActive&&!lightingSetStrobeActive(strobeActive)){server.send(409,"application/json","{\"error\":\"strobe-unsupported\"}");return;}
  if((hasAp||hasBrake||hasGesture)&&!lightingSettingsSave(permission,mode,strobeGesture)){server.send(503,"application/json","{\"error\":\"save-failed-or-busy\"}");return;}
  httpLightingStats();
}
