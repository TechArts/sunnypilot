using Cxx = import "/include/c++.capnp";
$Cxx.namespace("cereal");

@0xb526ba661d550a59;

# custom.capnp: a home for empty structs reserved for custom forks
# These structs are guaranteed to remain reserved and empty in mainline
# cereal, so use these if you want custom events in your fork.

# DO rename the structs
# DON'T change the identifier (e.g. @0x81c2f05a394cf4af)

struct ModularAssistiveDrivingSystem {
  state @0 :ModularAssistiveDrivingSystemState;
  enabled @1 :Bool;
  active @2 :Bool;
  available @3 :Bool;

  enum ModularAssistiveDrivingSystemState {
    disabled @0;
    paused @1;
    enabled @2;
    softDisabling @3;
    overriding @4;
  }
}

struct IntelligentCruiseButtonManagement {
  state @0 :IntelligentCruiseButtonManagementState;
  sendButton @1 :SendButtonState;
  vTarget @2 :Float32;

  enum IntelligentCruiseButtonManagementState {
    inactive @0;      # No button press or default state
    preActive @1;     # Pre-active state before transitioning to increasing or decreasing
    increasing @2;    # Increasing speed
    decreasing @3;    # Decreasing speed
    holding @4;       # Holding steady speed
  }

  enum SendButtonState {
    none @0;
    increase @1;
    decrease @2;
  }
}

# Same struct as Log.RadarState.LeadData
struct LeadData {
  dRel @0 :Float32;
  yRel @1 :Float32;
  vRel @2 :Float32;
  aRel @3 :Float32;
  vLead @4 :Float32;
  dPath @6 :Float32;
  vLat @7 :Float32;
  vLeadK @8 :Float32;
  aLeadK @9 :Float32;
  fcw @10 :Bool;
  status @11 :Bool;
  aLeadTau @12 :Float32;
  modelProb @13 :Float32;
  radar @14 :Bool;
  radarTrackId @15 :Int32 = -1;

  aLeadDEPRECATED @5 :Float32;
}

struct SelfdriveStateSP @0x81c2f05a394cf4af {
  mads @0 :ModularAssistiveDrivingSystem;
  intelligentCruiseButtonManagement @1 :IntelligentCruiseButtonManagement;
  buttonsPressed @2 :UInt16;
  buttonsReleaseToggle @3 :UInt16;

  enum AudibleAlert {
    none @0;

    engage @1;
    disengage @2;
    refuse @3;

    warningSoft @4;
    warningImmediate @5;

    prompt @6;
    promptRepeat @7;
    promptDistracted @8;

    # unused, these are reserved for upstream events so we don't collide
    reserved9 @9;
    reserved10 @10;
    reserved11 @11;
    reserved12 @12;
    reserved13 @13;
    reserved14 @14;
    reserved15 @15;
    reserved16 @16;
    reserved17 @17;
    reserved18 @18;
    reserved19 @19;
    reserved20 @20;
    reserved21 @21;
    reserved22 @22;
    reserved23 @23;
    reserved24 @24;
    reserved25 @25;
    reserved26 @26;
    reserved27 @27;
    reserved28 @28;
    reserved29 @29;
    reserved30 @30;

    promptSingleLow @31;
    promptSingleHigh @32;
  }
}

struct ModelManagerSP @0xaedffd8f31e7b55d {
  activeBundle @0 :ModelBundle;
  selectedBundle @1 :ModelBundle;
  availableBundles @2 :List(ModelBundle);

  struct DownloadUri {
    uri @0 :Text;
    sha256 @1 :Text;
  }

  enum DownloadStatus {
    notDownloading @0;
    downloading @1;
    downloaded @2;
    cached @3;
    failed @4;
    verifying @5;
  }

  struct DownloadProgress {
    status @0 :DownloadStatus;
    progress @1 :Float32;
    eta @2 :UInt32;
    speed @3 :Float32;
    canceling @4 :Bool;
    resuming @5 :Bool;
  }

  struct Chunk {
    fileName @0 :Text;
    sha256 @1 :Text;
  }

  struct Artifact {
    fileName @0 :Text;
    downloadUri @1 :DownloadUri;
    downloadProgress @2 :DownloadProgress;
    chunks @3 :List(Chunk);
  }

  struct Model {
    type @0 :Type;
    artifact @1 :Artifact;  # Main artifact
    metadata @2 :Artifact;  # Metadata artifact

    enum Type {
      supercombo @0;
      navigation @1;
      vision @2;
      policy @3;
      offPolicy @4;
      onPolicy @5;
      chunked @6;
    }
  }

  enum Runner {
    snpe @0;
    tinygrad @1;
    stock @2;
  }

  struct Override {
    key @0 :Text;
    value @1 :Text;
  }

  struct ModelBundle {
    index @0 :UInt32;
    internalName @1 :Text;
    displayName @2 :Text;
    models @3 :List(Model);
    status @4 :DownloadStatus;
    generation @5 :UInt32;
    environment @6 :Text;
    runner @7 :Runner;
    is20hz @8 :Bool;
    ref @9 :Text;
    minimumSelectorVersion @10 :UInt32;
    overrides @11 :List(Override);
  }
}

struct LongitudinalPlanSP @0xf35cc4560bbf6ec2 {
  longitudinalPlanSource @1 :LongitudinalPlanSource;
  smartCruiseControl @2 :SmartCruiseControl;
  speedLimit @3 :SpeedLimit;
  vTarget @4 :Float32;
  aTarget @5 :Float32;
  events @6 :List(OnroadEventSP.Event);
  e2eAlerts @7 :E2eAlerts;
  waitForGreen @8 :WaitForGreen;  # GV70 fork: the map lookup and the start-on-red guard (holdActive acts), plus logged-only fields

  deprecated :group {
    dec @0 :DynamicExperimentalControlDEPRECATED;
  }

  struct DynamicExperimentalControlDEPRECATED {
    state @0 :DynamicExperimentalControlState;
    enabled @1 :Bool;
    active @2 :Bool;

    enum DynamicExperimentalControlState {
      acc @0;
      blended @1;
    }
  }

  struct SmartCruiseControl {
    vision @0 :Vision;
    map @1 :Map;

    struct Vision {
      state @0 :VisionState;
      vTarget @1 :Float32;
      aTarget @2 :Float32;
      currentLateralAccel @3 :Float32;
      maxPredictedLateralAccel @4 :Float32;
      enabled @5 :Bool;
      active @6 :Bool;
    }

    struct Map {
      state @0 :MapState;
      vTarget @1 :Float32;
      aTarget @2 :Float32;
      enabled @3 :Bool;
      active @4 :Bool;
    }

    enum VisionState {
      disabled @0; # System disabled or inactive.
      enabled @1; # No predicted substantial turn on vision range.
      entering @2; # A substantial turn is predicted ahead, adapting speed to turn comfort levels.
      turning @3; # Actively turning. Managing acceleration to provide a roll on turn feeling.
      leaving @4; # Road ahead straightens. Start to allow positive acceleration.
      overriding @5; # System overriding with manual control.
    }

    enum MapState {
      disabled @0; # System disabled or inactive.
      enabled @1; # No predicted substantial turn on map range.
      turning @2; # Actively turning. Managing acceleration to provide a roll on turn feeling.
      overriding @3; # System overriding with manual control.
    }
  }

  struct SpeedLimit {
    resolver @0 :Resolver;
    assist @1 :Assist;

    struct Resolver {
      speedLimit @0 :Float32;
      distToSpeedLimit @1 :Float32;
      source @2 :Source;
      speedLimitOffset @3 :Float32;
      speedLimitLast @4 :Float32;
      speedLimitFinal @5 :Float32;
      speedLimitFinalLast @6 :Float32;
      speedLimitValid @7 :Bool;
      speedLimitLastValid @8 :Bool;
      schoolZoneDEPRECATED @9 :Bool;
    }

    struct Assist {
      state @0 :AssistState;
      enabled @1 :Bool;
      active @2 :Bool;
      vTarget @3 :Float32;
      aTarget @4 :Float32;
    }

    enum Source {
      none @0;
      car @1;
      map @2;
    }

    enum AssistState {
      disabled @0;
      inactive @1; # No speed limit set or not enabled by parameter.
      preActive @2;
      pending @3; # Awaiting new speed limit.
      adapting @4; # Reducing speed to match new speed limit.
      active @5; # Cruising at speed limit.
    }
  }

  enum LongitudinalPlanSource {
    cruise @0;
    sccVision @1;
    sccMap @2;
    speedLimitAssist @3;
  }

  struct E2eAlerts {
    greenLightAlert @0 :Bool;
    leadDepartAlert @1 :Bool;
    redLightAlert @2 :Bool;
  }

  struct WaitForGreen {
    mapValid @0 :Bool;
    mapAheadKind @1 :Int8;  # -1 none, 0 light, 1 stop sign, 2 light at a crossing (map_signals)
    mapAheadDistance @2 :Float32;  # m to the stop line
    mapNearStopKind @3 :Int8;  # mapped node near the model's stop point, as above
    mappedLight @4 :Bool;  # this stop is at a mapped light
    lightState @5 :TrafficLightSP.State;
    crossingAge @6 :Float32;  # s since the radar last saw a car crossing ahead
    wouldHoldDEPRECATED @7 :Bool;
    wouldAlarm @8 :Bool;
    active @9 :Bool;  # false: off (plannerd without it, or an error this drive): no map lookup (cruise gain ungated near lights), no guard; fields default
    yellowState @10 :TrafficLightSP.State;  # the approach window's colour (trafficLightSP.approachState) at a mapped light ahead
    yellowWouldBrake @11 :Bool;  # amber or red ahead and a stop at the mapped line needs at most YELLOW_MAX_DECEL
    yellowAccel @12 :Float32;  # m/s^2, the stop it would ask (0 when it would not)
    mapHold @13 :Bool;  # active: no acceleration near a mapped light (cruise_gain.map_hold)
    guardHold @14 :Bool;  # the start-on-red guard would hold this frame (logged with DriverProfile wait_for_green.hold off too)
    holdActive @15 :Bool;  # it holds: the plan is a stop with no positive accel
    redLatch @16 :Bool;  # traffic_lightd read red at this stop and no green since
    holdReleased @17 :Bool;  # gas, RES+, a car ahead or openpilot long off released this stop's hold until the car next moves
    evenStopAccel @18 :Float32;  # shadow: m/s^2 a steady stop to the mapped light's line would ask (cruise_gain.EvenStop), 0 when off
    signHold @19 :Bool;  # a car crossing ahead at the mapped stop sign the car stopped at: the plan holds the stop (openpilot long; logged with the hold off too)
    greenLift @20 :Bool;  # the approach reads the mapped light ahead green while the map hold would be on: no gate, no hold (cruise_gain)
  }
}

struct OnroadEventSP @0xda96579883444c35 {
  events @0 :List(Event);

  struct Event {
    name @0 :EventName;

    # event types
    enable @1 :Bool;
    noEntry @2 :Bool;
    warning @3 :Bool;   # alerts presented only when  enabled or soft disabling
    userDisable @4 :Bool;
    softDisable @5 :Bool;
    immediateDisable @6 :Bool;
    preEnable @7 :Bool;
    permanent @8 :Bool; # alerts presented regardless of openpilot state
    overrideLateral @10 :Bool;
    overrideLongitudinal @9 :Bool;
  }

  enum EventName {
    lkasEnable @0;
    lkasDisable @1;
    manualSteeringRequired @2;
    manualLongitudinalRequired @3;
    silentLkasEnable @4;
    silentLkasDisable @5;
    silentBrakeHold @6;
    silentWrongGear @7;
    silentReverseGear @8;
    silentDoorOpen @9;
    silentSeatbeltNotLatched @10;
    silentParkBrake @11;
    controlsMismatchLateral @12;
    hyundaiRadarTracksConfirmed @13;
    experimentalModeSwitchedDEPRECATED @14;
    wrongCarModeAlertOnly @15;
    pedalPressedAlertOnly @16;
    laneTurnLeft @17;
    laneTurnRight @18;
    speedLimitPreActive @19;
    speedLimitActive @20;
    speedLimitChanged @21;
    speedLimitPending @22;
    e2eChime @23;
    laneChangeRoadEdge @24;
    bigModelReady @25;
    redLightAlert @26;
    stopSignAlert @27;
    brakeNowAlert @28;
    overSpeedAlert @29;
    speedLimitFollowActive @30;
    speedLimitSchoolZoneDEPRECATED @31;
    waitForGreenHold @32;
    waitForGreenPrompt @33;
    mainNotAccepted @34;  # a MAIN press with cruise main off that the camera dropped (selfdrived MainNotAccepted)
    crossTrafficAlert @35;  # moving off or creeping with a car crossing toward the path (WaitForGreen.cross_alert)
    crossTrafficHold @36;  # stopped at a mapped stop sign while a car crosses: the plan holds the stop (WaitForGreen.sign_hold)
  }
}

struct CarParamsSP @0x80ae746ee2596b11 {
  flags @0 :UInt32;        # flags for car specific quirks in sunnypilot
  safetyParam @1 : Int16;  # flags for sunnypilot's custom safety flags
  pcmCruiseSpeed @3 :Bool;
  intelligentCruiseButtonManagementAvailable @4 :Bool;
  enableGasInterceptor @5 :Bool;
  hyundaiTakeoverTorque @6 :UInt16;  # GV70 steering takeover filter, 0 = off
  hyundaiTakeoverReleaseTorque @7 :UInt16;
  hyundaiTakeoverHoldMs @8 :UInt16;
  hyundaiResumeAngleRateX10 @9 :UInt16;  # deg per frame x 10

  neuralNetworkLateralControl @2 :NeuralNetworkLateralControl;

  struct NeuralNetworkLateralControl {
    model @0 :Model;
    fuzzyFingerprint @1 :Bool;

    struct Model {
      path @0 :Text;
      name @1 :Text;
    }
  }
}

struct CarControlSP @0xa5cd762cd951a455 {
  mads @0 :ModularAssistiveDrivingSystem;
  params @1 :List(Param);
  leadOne @2 :LeadData;
  leadTwo @3 :LeadData;
  intelligentCruiseButtonManagement @4 :IntelligentCruiseButtonManagement;
  clusterAlert @5 :ClusterAlert;  # one-shot red/green-light cue for the car's instrument cluster

  enum ClusterAlert {
    none @0;
    red @1;
    green @2;
  }

  struct Param {
    key @0 :Text;
    type @2 :ParamType;
    value @3 :Data;

    valueDEPRECATED @1 :Text; # The data type change may cause issues with backwards compatibility.
  }

  enum ParamType {
    string @0;
    bool @1;
    int @2;
    float @3;
    time @4;
    json @5;
    bytes @6;
  }
}

struct BackupManagerSP @0xf98d843bfd7004a3 {
  backupStatus @0 :Status;
  restoreStatus @1 :Status;
  backupProgress @2 :Float32;
  restoreProgress @3 :Float32;
  lastError @4 :Text;
  currentBackup @5 :BackupInfo;
  backupHistory @6 :List(BackupInfo);

  enum Status {
    idle @0;
    inProgress @1;
    completed @2;
    failed @3;
  }

  struct Version {
    major @0 :UInt16;
    minor @1 :UInt16;
    patch @2 :UInt16;
    build @3 :UInt16;
    branch @4 :Text;
  }

  struct MetadataEntry {
    key @0 :Text;
    value @1 :Text;
    tags @2 :List(Text);
  }

  struct BackupInfo {
    deviceId @0 :Text;
    version @1 :UInt32;
    config @2 :Text;
    isEncrypted @3 :Bool;
    createdAt @4 :Text;  # ISO timestamp
    updatedAt @5 :Text;  # ISO timestamp
    sunnypilotVersion @6 :Version;
    backupMetadata @7 :List(MetadataEntry);
  }
}

struct CarStateSP @0xb86e6369214c01c8 {
  speedLimit @0 :Float32;
  cameraStopSign @1 :Bool;  # Hyundai CAN-FD CCNC camera flags a stop sign ahead (CCNC_0x162 SIGNS == 8)
  navSpeedLimit @2 :Float32;  # Hyundai CAN-FD CCNC car navigation speed limit (HU_Navi_ISLW_PE), m/s, 0 = none
  customButton @3 :Bool;  # Hyundai CAN-FD CCNC programmable steering-wheel button held (SWRC_01 Audio_CustomSw3Sta), false when SWRC_01 is stale
  speedLimitSchoolSign @4 :Bool;  # Hyundai CAN-FD CCNC camera saw a "School Crossing" sign (FR_CMR_02_100ms ISLA_AddtnlSign == 1)
  # set by card (openpilot/sunnypilot/selfdrive/car/speed_limit_follow.py), not by the car interface
  speedLimitFollow @5 :Bool;  # openpilot cruise follows the speed limit (engaged with a long MAIN press)
  speedLimitFollowOffset @6 :Float32;  # the offset over the limit in use, mph or km/h as displayed
  speedLimitSchoolPendingDEPRECATED @7 :Bool;
  mainCruiseLong @8 :Bool;  # Hyundai CAN-FD CCNC: the car's long-MAIN bit held (CRUISE_BUTTONS NORMAL_CRUISE_MAIN_BTN); a short MAIN is ADAPTIVE_CRUISE_MAIN_BTN
  speedLimitFollowClass @9 :SpeedLimitFollowClass;  # card: the class of the follow's last known limit this session (its offset), none before one
  speedLimitFollowFeedback @10 :UInt8;  # card: +1 (wrapping) for each RES+/SET- the low-limit offset's range dropped: the follow alert plays again

  enum SpeedLimitFollowClass {
    none @0;  # not following, or no limit known yet this session
    street @1;
    low @2;  # at or below DriverProfile.speed_limit.low_limit_max_mph (km/h display: 50): the low-limit offset
    freeway @3;  # at or above speed_limit.freeway_min_mph (km/h display: 90)
    schoolDEPRECATED @4;
  }
}

struct LiveMapDataSP @0xf416ec09499d9d19 {
  speedLimitValid @0 :Bool;
  speedLimit @1 :Float32;
  speedLimitAheadValid @2 :Bool;
  speedLimitAhead @3 :Float32;
  speedLimitAheadDistance @4 :Float32;
  roadName @5 :Text;
}

struct ModelDataV2SP @0xa1680744031fdb2d {
  laneTurnDirection @0 :TurnDirection;
  leftLaneChangeEdgeBlock @1 :Bool;
  rightLaneChangeEdgeBlock @2 :Bool;
  blendfulCurvature @3 :Float32;
  blendfulTrust @4 :Float32;
  modelCurvature @5 :Float32;
  blendfulGoingAround @6 :Bool;
  blendfulLeftProb @7 :Float32;
  blendfulRightProb @8 :Float32;
  blendfulLaneWidth @9 :Float32;

  enum TurnDirection {
    none @0;
    turnLeft @1;
    turnRight @2;
  }
}

struct GpsLocationSP @0xcb9fd56c7057593a {
  latitude @0 :Float64;
  longitude @1 :Float64;
  speed @2 :Float32;
  bearingDeg @3 :Float32;
  horizontalAccuracy @4 :Float32;  # m
  bearingAccuracyDeg @5 :Float32;
  hasFix @6 :Bool;
  gpsOK @7 :Bool;  # a raw fix arrived in the last 2 s
  fused @8 :Bool;  # false while passing the raw fix through
}

struct CustomReserved11 @0xc2243c65e0340384 {
}

struct CustomReserved12 @0x9ccdc8676701b412 {
}

struct CustomReserved13 @0xcd96dafb67a082d0 {
}

struct CustomReserved14 @0xb057204d7deadf3f {
}

struct CustomReserved15 @0xbd443b539493bc68 {
}

struct CustomReserved16 @0xfc6241ed8877b611 {
}

struct CustomReserved17 @0xa30662f84033036c {
}

# GV70 fork: shadow pedestrian alarm (pedestriand): person boxes on the road camera and the lane rule's verdict; logged only, no alert
struct PedestrianSP @0xc86a3d38d13eb3ef {
  state @0 :State;
  frameId @1 :UInt32;
  processingTime @2 :Float32;  # s: frame conversion and the detector
  night @3 :Bool;  # the frame was brightened before the detector
  boxes @4 :UInt8;  # person boxes in this frame
  people @5 :List(Person);  # confirmed people (tracked over CONFIRM_N frames), car frame
  danger @6 :Danger;  # valid when hasDanger
  hasDanger @7 :Bool;
  wouldChime @8 :Bool;  # the lane rule's chime this frame (re-armed after REARM_S without danger)
  modelFrameDropPerc @9 :Float32;  # modelV2.frameDropPerc when this frame was read: the back-off guard's input
  modelExecutionTime @10 :Float32;  # s, modelV2.modelExecutionTime

  struct Person {
    trackId @0 :UInt16;
    d @1 :Float32;  # m ahead
    y @2 :Float32;  # m, + left
    lat @3 :Float32;  # m from openpilot's planned path, + left
  }

  struct Danger {
    kind @0 :Kind;
    trackId @1 :UInt16;
    d @2 :Float32;  # m ahead
    lat @3 :Float32;  # m from the planned path
    arriveS @4 :Float32;  # s until the car's front reaches them
    stopM @5 :Float32;  # m ahead the car stops at its current braking, -1 when not braking
    closing @6 :Float32;  # m/s toward the path
  }

  enum Kind {
    none @0;
    inLane @1;  # inside the planned path's corridor
    entering @2;  # closing on it, inside it when the car gets there
  }

  enum State {
    off @0;  # no frame, or a step failed
    compiling @1;  # building the detector's GPU cache (first drive after an install)
    running @2;
    backedOff @3;  # the driving model dropped frames or ran slow: detector paused
  }
}

# GV70 fork: traffic light colour at a stop from the road camera (traffic_lightd); takes the last reserved slot
struct TrafficLightSP @0xa4f1eb3323f5f582 {
  state @0 :State;
  redHeads @1 :UInt8;  # red heads found at the start of the stop
  redBlobs @2 :UInt16;  # in this frame
  greenBlobs @3 :UInt16;
  frameId @4 :UInt32;
  processingTime @5 :Float32;  # s
  approachState @6 :State;  # approaching a mapped light: the colour in the window around the signal (none, green, amber, red)
  approachDistance @7 :Float32;  # m to the mapped stop line, -1 when not approaching
  windowRed @8 :UInt8;  # lamp-sized blobs in the window this frame
  windowAmber @9 :UInt8;
  windowGreen @10 :UInt8;

  enum State {
    none @0;  # moving, or no frame
    collecting @1;  # the first 2 s of a stop
    noRed @2;  # no red head at this stop
    red @3;
    green @4;
    amber @5;  # approach only
  }
}
