import { createWidget, widget, align, prop } from '@zos/ui'
import { getDeviceInfo } from '@zos/device'
import { BasePage } from '@zeppos/zml/base-page'

let W = 466, H = 466
try {
  const info = getDeviceInfo()
  W = info.width || 466
  H = info.height || 466
} catch (e) {}

const cx = W / 2
const cy = H / 2
const minDim = Math.min(W, H)

// ---------------------------------------------------------------------------
// Ring layout: outer = Claude, middle = Codex, inner = Gemini.
// ---------------------------------------------------------------------------
const LINE_WIDTH = Math.round(minDim * 0.075)
const GAP        = Math.round(minDim * 0.02)

const RINGS = [
  { key: 'claude', label: 'Claude', color: 0xd97757 },
  { key: 'codex',  label: 'Codex',  color: 0x10a37f },
  { key: 'gemini', label: 'Gemini', color: 0x4285f4 },
]

RINGS.forEach((ring, i) => {
  ring.radius = Math.round(minDim * 0.46) - i * (LINE_WIDTH + GAP)
})

const TRACK_COLOR = 0x2a2a2a
const START_ANGLE = -90
const END_ANGLE   = 270

function fmtLabel(ring, data) {
  if (!data) return ring.label + '  --'
  if (ring.key === 'claude') {
    const v = data.costUSD
    return ring.label + (v != null ? '  $' + Number(v).toFixed(2) : '  --')
  }
  if (ring.key === 'codex') {
    const v = data.windowUsedPct
    return ring.label + (v != null ? '  ' + Math.round(v) + '%' : '  --')
  }
  if (ring.key === 'gemini') {
    const v = data.todayRequests
    return ring.label + (v != null ? '  ' + v + '次' : '  --')
  }
  return ring.label + '  --'
}

function getPct(ring, data) {
  if (!data) return 0
  if (ring.key === 'claude')  return Math.min(100, ((data.costUSD || 0) / 5.0) * 100)
  if (ring.key === 'codex')   return Math.min(100, data.windowUsedPct || 0)
  if (ring.key === 'gemini')  return Math.min(100, ((data.todayRequests || 0) / 1000) * 100)
  return 0
}

Page(
  BasePage({
    state: {
      progressWidgets: {},
      labelWidgets: {},
      timeWidget: null,
    },

    build() {
      // Title
      createWidget(widget.TEXT, {
        x: 0,
        y: Math.round(H * 0.06),
        w: W,
        h: 32,
        text: 'Token 用量',
        text_size: 22,
        align_h: align.CENTER_H,
        color: 0xaaaaaa,
      })

      // Background tracks + progress rings
      RINGS.forEach((ring) => {
        createWidget(widget.ARC, {
          center_x: cx, center_y: cy,
          radius: ring.radius,
          start_angle: START_ANGLE, end_angle: END_ANGLE,
          color: TRACK_COLOR,
          line_width: LINE_WIDTH,
        })
        this.state.progressWidgets[ring.key] = createWidget(widget.ARC_PROGRESS, {
          center_x: cx, center_y: cy,
          radius: ring.radius,
          start_angle: START_ANGLE, end_angle: END_ANGLE,
          color: ring.color,
          line_width: LINE_WIDTH,
          level: 0,
        })
      })

      // Center labels
      const lineH  = 30
      const startY = cy - (RINGS.length * lineH) / 2 - 6
      RINGS.forEach((ring, i) => {
        this.state.labelWidgets[ring.key] = createWidget(widget.TEXT, {
          x: 0,
          y: startY + i * lineH,
          w: W,
          h: lineH,
          text: ring.label + '  --',
          text_size: 22,
          align_h: align.CENTER_H,
          color: ring.color,
        })
      })

      this.state.timeWidget = createWidget(widget.TEXT, {
        x: 0,
        y: startY + RINGS.length * lineH + 10,
        w: W,
        h: 24,
        text: '載入中...',
        text_size: 16,
        align_h: align.CENTER_H,
        color: 0x777777,
      })

      this.fetchUsage()
    },

    fetchUsage() {
      this.request({ method: 'GET_USAGE' })
        .then((data) => {
          if (!data || data.error) {
            this.state.timeWidget.setProperty(prop.MORE, { text: '連線失敗' })
            return
          }
          RINGS.forEach((ring) => {
            const pct = getPct(ring, data[ring.key])
            this.state.progressWidgets[ring.key].setProperty(prop.MORE, {
              center_x: cx, center_y: cy,
              radius: ring.radius,
              start_angle: START_ANGLE, end_angle: END_ANGLE,
              color: ring.color, line_width: LINE_WIDTH,
              level: pct,
            })
            this.state.labelWidgets[ring.key].setProperty(prop.MORE, {
              text: fmtLabel(ring, data[ring.key]),
            })
          })
          if (data.updatedAt) {
            this.state.timeWidget.setProperty(prop.MORE, {
              text: '更新 ' + data.updatedAt.slice(5, 16).replace('T', ' '),
            })
          }
        })
        .catch(() => {
          this.state.timeWidget.setProperty(prop.MORE, { text: '連線失敗，稍後重試' })
        })
    },
  })
)
