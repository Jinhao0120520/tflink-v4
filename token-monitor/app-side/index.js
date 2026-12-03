import { BaseSideService } from '@zeppos/zml/base-side'

// Replace with your Cloudflare Worker's /usage endpoint.
const USAGE_URL = 'https://token-monitor.<your-subdomain>.workers.dev/usage'

AppSideService(
  BaseSideService({
    onInit() {},
    onRequest(req, res) {
      if (req.method === 'GET_USAGE') {
        fetch({ url: USAGE_URL, method: 'GET' })
          .then((result) => {
            const body = typeof result.body === 'string'
              ? JSON.parse(result.body)
              : result.body
            res(null, body)
          })
          .catch((err) => {
            res(null, { error: String(err) })
          })
      }
    },
    onRun() {},
    onDestroy() {},
  })
)
