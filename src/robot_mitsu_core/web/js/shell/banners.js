// shell/banners.js - OWNER: UI implementer A.
// Full-width notices at the top of the main area (docs/WEB.md 2 and 6). They
// take their room from the main area - never from the two bars:
//   * UI and core versions do not match (no commands except stop / jog.stop);
//   * the files under web/ changed since this page was loaded - reload;
//   * the page modules could not be loaded (a broken file under js/pages/);
//   * the sticky notice of the core (`core.notice`), with Dismiss for operators
//     (it then disappears for every client).
import { html } from '../lib.js';
import { Button } from '../ui/index.js';
import { canSend } from '../store.js';

export function Banners({ ctx }) {
  const { t } = ctx;
  const mismatch = ctx.useStore((s) => s.conn.status === 'version_mismatch');
  const updated = ctx.useStore((s) => !!s.ui.uiUpdated);
  const pagesError = ctx.useStore((s) => s.ui.pagesError || '');
  const notice = ctx.useStore((s) => (s.conn.status === 'open' && s.state && s.state.core.notice.id ? s.state.core.notice : null));
  const canDismiss = ctx.useStore((s) => canSend(s, 'notice.dismiss'));
  if (!mismatch && !updated && !pagesError && !notice) return null;
  const reload = () => location.reload();
  return html`<div class="shell-banners">
    ${mismatch ? html`<div class="shell-banner shell-banner--error" role="alert">
      <span class="shell-banner__text">${t('conn.version_mismatch')}</span>
      <${Button} label=${t('app.reload_now')} onClick=${reload} /></div>` : null}
    ${updated && !mismatch ? html`<div class="shell-banner" role="status">
      <span class="shell-banner__text">${t('app.reload')}</span>
      <${Button} label=${t('app.reload_now')} onClick=${reload} /></div>` : null}
    ${pagesError ? html`<div class="shell-banner shell-banner--error" role="alert">
      <span class="shell-banner__text">${t('app.pages_failed', { error: pagesError })}</span></div>` : null}
    ${notice ? html`<div class="shell-banner" role="alert" data-notice=${notice.id}>
      <span class="shell-banner__text">${notice.text}</span>
      <${Button} label=${t('notice.dismiss')} disabled=${!canDismiss}
                 onClick=${() => ctx.cmd('notice.dismiss', { id: notice.id })} /></div>` : null}
  </div>`;
}
