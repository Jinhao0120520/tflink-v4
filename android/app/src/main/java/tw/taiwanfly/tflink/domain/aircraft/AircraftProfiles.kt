package tw.taiwanfly.tflink.domain.aircraft

object AircraftProfiles {
    val PROFILE_4OO = AircraftProfile(
        id = "4oo",
        rc1 = RcCalibration(min = 1107, trim = 1511, max = 1925, dz = 20),
        rc2 = RcCalibration(min = 1105, trim = 1505, max = 1925, dz = 20),
        rc3 = RcCalibration(min = 1105, trim = 1105, max = 1925, dz = 30),
        rc4 = RcCalibration(min = 1105, trim = 1515, max = 1925, dz = 20),
        throttleCenterUs = 1580,
        thrDz = 100,
        motThstHover = 0.125,
        rcOptions = 32,
        armingRudder = 2,
        rc7Option = 31,
        targetSystem = 1,
        gcsSystem = 255,
        preferredUartBaud = 57600,
        rcOverrideTimeSec = 3,
        fsGcsEnable = 0,
        armingCheck = 0,
        battFsLowAct = 0,
        battFsCrtAct = 0,
        landSpeedCmPerSec = 50,
        landReposition = 1
    )
}
