package tw.taiwanfly.tflink.domain.aircraft

data class RcCalibration(
    val min: Int,
    val trim: Int,
    val max: Int,
    val dz: Int
) {
    init {
        require(min in 800..2200) { "RC min out of bounds: $min" }
        require(max in 800..2200 && max > min) { "RC max out of bounds: $max" }
        require(trim in min..max) { "RC trim $trim must be within [$min, $max]" }
        require(dz >= 0) { "RC deadzone must be non-negative: $dz" }
    }
}
