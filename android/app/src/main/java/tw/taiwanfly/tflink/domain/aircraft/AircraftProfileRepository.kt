package tw.taiwanfly.tflink.domain.aircraft

import kotlinx.coroutines.flow.MutableStateFlow
import kotlinx.coroutines.flow.StateFlow
import kotlinx.coroutines.flow.asStateFlow

interface AircraftProfileRepository {
    val activeProfile: StateFlow<AircraftProfile>
    fun selectProfile(profileId: String): Boolean
}

class DefaultAircraftProfileRepository(
    initialProfile: AircraftProfile = AircraftProfiles.PROFILE_4OO
) : AircraftProfileRepository {
    private val profiles = mapOf(AircraftProfiles.PROFILE_4OO.id to AircraftProfiles.PROFILE_4OO)
    private val _activeProfile = MutableStateFlow(initialProfile)
    override val activeProfile: StateFlow<AircraftProfile> = _activeProfile.asStateFlow()

    override fun selectProfile(profileId: String): Boolean {
        val target = profiles[profileId] ?: return false
        _activeProfile.value = target
        return true
    }
}
