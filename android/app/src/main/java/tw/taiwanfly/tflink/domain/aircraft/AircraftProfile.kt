package tw.taiwanfly.tflink.domain.aircraft

data class AircraftProfile(
    val id: String,
    val rc1: RcCalibration,
    val rc2: RcCalibration,
    val rc3: RcCalibration,
    val rc4: RcCalibration,
    val throttleCenterUs: Int,
    val thrDz: Int,
    val motThstHover: Double,
    val rcOptions: Int,
    val armingRudder: Int,
    val rc7Option: Int,
    val targetSystem: Int,
    val gcsSystem: Int,
    val preferredUartBaud: Int,
    val rcOverrideTimeSec: Int,
    val fsGcsEnable: Int,
    val armingCheck: Int,
    val battFsLowAct: Int,
    val battFsCrtAct: Int,
    val landSpeedCmPerSec: Int,
    val landReposition: Int
) {
    val isGcsFailsafeEnabled: Boolean
        get() = fsGcsEnable != 0

    val isBatteryFailsafeEnabled: Boolean
        get() = battFsLowAct != 0 || battFsCrtAct != 0

    val isPreArmCheckEnabled: Boolean
        get() = armingCheck != 0
}
