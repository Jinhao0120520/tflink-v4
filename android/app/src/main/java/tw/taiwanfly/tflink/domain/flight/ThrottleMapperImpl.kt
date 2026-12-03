package tw.taiwanfly.tflink.domain.flight

import tw.taiwanfly.tflink.domain.aircraft.AircraftProfile
import tw.taiwanfly.tflink.domain.aircraft.AircraftProfiles
import kotlin.math.abs

/**
 * Two-segment asymmetric 7-tier discrete throttle mapper (§5.2):
 * LOW = 1105, CENTER = 1580, MAX = 1925
 * L in {0, 1, 5, 10, 20, 40, 50, 70}
 * - negative: round_half_up(CENTER - (L / 70) * (CENTER - LOW))
 * - zero:     CENTER (1580)
 * - positive: round_half_up(CENTER + (L / 100) * (MAX - CENTER))
 *
 * Uses exact integer fraction arithmetic to avoid floating-point rounding drift.
 * Pre-ARM and ARMED_LOW always output 1105.
 * LANDING outputs 1580 neutral deadband override (when no hardware RC receiver is attached).
 */
class ThrottleMapperImpl(
    private val profile: AircraftProfile = AircraftProfiles.PROFILE_4OO
) : ThrottleMapper {

    private val lowUs: Int = profile.rc3.min
    private val centerUs: Int = profile.throttleCenterUs
    private val maxUs: Int = profile.rc3.max

    override fun map(phase: FlightPhase, signedLevelPercent: Int): Int {
        return when (phase) {
            FlightPhase.DISCONNECTED,
            FlightPhase.DISARMED,
            FlightPhase.ARMING,
            FlightPhase.ARMED_LOW,
            FlightPhase.EMERGENCY_LOCK -> lowUs

            FlightPhase.LANDING -> centerUs

            FlightPhase.CENTER_APPROACH -> {
                // During upward sweep from bottom (-70% -> 0%), only negative or zero levels apply
                val clamped = signedLevelPercent.coerceIn(-70, 0)
                mapLatchedLevelToPwm(clamped)
            }

            FlightPhase.CENTER_LATCHED,
            FlightPhase.CLIMB_REQUEST,
            FlightPhase.FLYING,
            FlightPhase.LINK_LOST -> {
                mapLatchedLevelToPwm(signedLevelPercent)
            }
        }
    }

    fun mapLatchedLevelToPwm(signedLevelPercent: Int): Int {
        val levelMag = normalizeToValidTier(abs(signedLevelPercent))
        if (levelMag == 0 || signedLevelPercent == 0) {
            return centerUs
        }
        return if (signedLevelPercent < 0) {
            // round_half_up(CENTER - (L * (CENTER - LOW)) / 70)
            val span = centerUs - lowUs // 1580 - 1105 = 475
            val delta = (levelMag * span + 35) / 70
            (centerUs - delta).coerceIn(lowUs, maxUs)
        } else {
            // round_half_up(CENTER + (L * (MAX - CENTER)) / 100)
            val span = maxUs - centerUs // 1925 - 1580 = 345
            val delta = (levelMag * span + 50) / 100
            (centerUs + delta).coerceIn(lowUs, maxUs)
        }
    }

    private fun normalizeToValidTier(magnitude: Int): Int {
        require(magnitude in VALID_TIERS) {
            "Continuous throttle is forbidden in V4; level $magnitude must be one of ${VALID_TIERS.toList()}"
        }
        return magnitude
    }

    companion object {
        val VALID_TIERS = intArrayOf(0, 1, 5, 10, 20, 40, 50, 70)
    }
}
