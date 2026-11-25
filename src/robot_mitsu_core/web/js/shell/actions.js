// shell/actions.js - OWNER: UI implementer A.
// ctx.actions: THE one implementation of Run / Pause / Resume / Stop
// (docs/WEB.md 3.2 and 6). The action bar uses it; a page that needs one of
// these calls ctx.actions too - never its own copy - so the behaviour (what
// is confirmed, what is shown when it fails) cannot diverge.
// FROZEN: createActions(ctx) -> { run(), pause(), resume(), stop() }, each
// returning a Promise that never rejects.
export function createActions(ctx) {
  const { api, store, toast, t } = ctx;
  let stopSeq = 0;
  return {
    /** Run the open program from step 0 with the current loop setting. The core
     *  runs the open document, saved or not - no confirmation. -> true when accepted. */
    async run() { return (await ctx.cmd('program.run', {})) !== null; },
    async pause() { return (await ctx.cmd('program.pause', {})) !== null; },
    async resume() { return (await ctx.cmd('program.resume', {})) !== null; },
    /** STOP: every role, every state, with or without the control token.
     *  WebSocket when open, POST /api/stop otherwise or when the reply is late
     *  (api.stop). A stop that reached nobody is shown as a permanent
     *  full-width banner (store.ui.stopFailed) until the next successful one.
     *  -> true when the core answered (also when it could not write to the PLC:
     *  that is said in a toast with the core's text). */
    async stop() {
      const seq = ++stopSeq;
      try {
        const data = await api.stop();
        // the newest STOP decides what the banner shows
        if (seq === stopSeq || !store.get().ui.stopFailed) store.setIn('ui', { stopFailed: false });
        if (data && data.stop_sent === false) toast.error(data.text || t('action.stop_failed'));
        else toast.info(t('action.stop_sent'), 1500);
        return true;
      } catch (e) {
        if (seq === stopSeq) store.setIn('ui', { stopFailed: true });
        return false;
      }
    },
  };
}
