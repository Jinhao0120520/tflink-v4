package tw.taiwanfly.tflink.domain.input

/**
 * Multi-touch pointer ownership tracker (Q05):
 * Ensures left joystick and right joystick track independent pointer IDs without cross-contamination.
 */
class PointerTracker {
    var leftPointerId: Int? = null
        private set
    var rightPointerId: Int? = null
        private set

    fun claimLeft(pointerId: Int): Boolean {
        if (rightPointerId == pointerId) return false
        if (leftPointerId != null && leftPointerId != pointerId) return false
        leftPointerId = pointerId
        return true
    }

    fun claimRight(pointerId: Int): Boolean {
        if (leftPointerId == pointerId) return false
        if (rightPointerId != null && rightPointerId != pointerId) return false
        rightPointerId = pointerId
        return true
    }

    fun isLeftOwner(pointerId: Int): Boolean = leftPointerId == pointerId

    fun isRightOwner(pointerId: Int): Boolean = rightPointerId == pointerId

    fun releaseLeft(pointerId: Int): Boolean {
        if (leftPointerId != pointerId) return false
        leftPointerId = null
        return true
    }

    fun releaseRight(pointerId: Int): Boolean {
        if (rightPointerId != pointerId) return false
        rightPointerId = null
        return true
    }

    fun releaseAll() {
        leftPointerId = null
        rightPointerId = null
    }
}
