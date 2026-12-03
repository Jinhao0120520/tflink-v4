package tw.taiwanfly.tflink.ui.components

import androidx.compose.foundation.background
import androidx.compose.foundation.layout.Column
import androidx.compose.foundation.layout.fillMaxSize
import androidx.compose.foundation.layout.fillMaxWidth
import androidx.compose.foundation.layout.padding
import androidx.compose.foundation.lazy.LazyColumn
import androidx.compose.foundation.lazy.itemsIndexed
import androidx.compose.foundation.lazy.rememberLazyListState
import androidx.compose.foundation.shape.RoundedCornerShape
import androidx.compose.material3.Text
import androidx.compose.runtime.Composable
import androidx.compose.runtime.LaunchedEffect
import androidx.compose.ui.Modifier
import androidx.compose.ui.graphics.Color
import androidx.compose.ui.text.font.FontFamily
import androidx.compose.ui.unit.dp
import androidx.compose.ui.unit.sp
import tw.taiwanfly.tflink.data.FlightLogEntry

/**
 * Left scrollable message panel (§0.1, §4.1):
 * - No field title header.
 * - Automatically scrolls to the newest message whenever a new log arrives while allowing manual scrolling.
 */
@Composable
fun MessagePanel(
    logs: List<FlightLogEntry>,
    statusBanner: String,
    modifier: Modifier = Modifier
) {
    val listState = rememberLazyListState()

    LaunchedEffect(logs.size, logs.lastOrNull()?.id) {
        if (logs.isNotEmpty()) {
            listState.animateScrollToItem(logs.lastIndex)
        }
    }

    Column(
        modifier = modifier
            .fillMaxSize()
            .background(Color(0xFF141E28), RoundedCornerShape(6.dp))
            .padding(horizontal = 6.dp, vertical = 4.dp)
    ) {
        LazyColumn(
            state = listState,
            modifier = Modifier
                .weight(1f)
                .fillMaxWidth()
        ) {
            itemsIndexed(logs, key = { idx, entry -> "${entry.id}_$idx" }) { _, entry ->
                val color = when {
                    entry.severity.contains("EMG") || entry.severity.contains("ERR") -> Color(0xFFFF8A80)
                    entry.severity.contains("WARN") -> Color(0xFFFFD180)
                    else -> Color(0xFFCFD8DC)
                }
                Text(
                    text = "[${entry.severity}] ${entry.message}",
                    color = color,
                    fontSize = 10.sp,
                    fontFamily = FontFamily.Monospace,
                    modifier = Modifier.padding(vertical = 1.dp)
                )
            }
        }
    }
}

