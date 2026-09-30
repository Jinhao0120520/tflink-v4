package com.dronecontrol.app.data

internal fun connectionErrorMessage(error: Exception): String {
    val detail = error.localizedMessage ?: error.javaClass.simpleName
    return when {
        error is SecurityException || detail.contains("EPERM", true) || detail.contains("EACCES", true) ->
            "手機拒絕網路存取；請檢查 App 資訊中的 Wi-Fi／區域網路權限（$detail）"
        error is java.net.SocketTimeoutException ->
            "連線逾時；請確認 Wi-Fi 連線，並關閉其他瀏覽器串流分頁（$detail）"
        else -> detail
    }
}
