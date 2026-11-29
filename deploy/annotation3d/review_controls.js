/* Local-only review overlay; upstream source remains unchanged. */
(() => {
  'use strict';
  const token = window.annotationReviewToken;
  const scope = 'cam1_front_person_car';
  const originalFetch = window.fetch.bind(window);
  window.fetch = (input, init = {}) => {
    const request = new Request(input, init);
    if (new URL(request.url).origin !== location.origin) throw new Error('Offline review permits same-origin requests only');
    if (request.method !== 'GET' && request.method !== 'HEAD') {
      const headers = new Headers(request.headers);
      headers.set('X-Annotation3D-Token', token);
      if (!headers.has('Content-Type') || headers.get('Content-Type').startsWith('text/plain'))
        headers.set('Content-Type', 'application/json');
      return originalFetch(new Request(request, {headers}));
    }
    return originalFetch(request);
  };
  const open = XMLHttpRequest.prototype.open;
  const send = XMLHttpRequest.prototype.send;
  const header = XMLHttpRequest.prototype.setRequestHeader;
  XMLHttpRequest.prototype.open = function(method, url, ...rest) {
    this.reviewMethod = method.toUpperCase();
    this.reviewSameOrigin = new URL(url, location.href).origin === location.origin;
    this.reviewContentType = false;
    return open.call(this, method, url, ...rest);
  };
  XMLHttpRequest.prototype.setRequestHeader = function(key, value) {
    if (key.toLowerCase() === 'content-type') this.reviewContentType = true;
    return header.call(this, key, value);
  };
  XMLHttpRequest.prototype.send = function(body) {
    if (!this.reviewSameOrigin) throw new Error('Offline review permits same-origin requests only');
    if (this.reviewMethod === 'POST') {
      header.call(this, 'X-Annotation3D-Token', token);
      if (!this.reviewContentType) header.call(this, 'Content-Type', 'application/json');
    }
    return send.call(this, body);
  };
  const style = document.createElement('style');
  style.textContent = '#main-editor{height:calc(100vh - 44px)!important}' +
    '#annotation-review-bar{position:fixed;bottom:0;left:0;right:0;height:44px;z-index:100000;display:flex;align-items:center;gap:10px;padding:0 12px;background:#202832;color:#eef3f8;font:13px sans-serif;box-sizing:border-box}' +
    '#annotation-review-bar input{width:90px}#annotation-review-bar button{padding:5px 10px}#annotation-review-status{overflow:hidden;text-overflow:ellipsis;white-space:nowrap}';
  document.head.appendChild(style);
  const bar = document.createElement('aside');
  bar.id = 'annotation-review-bar';
  bar.innerHTML = '<span>离线复核 · 保存≠已确认</span><label>reviewer <input id="annotation-reviewer" value="agpc" maxlength="128"></label>' +
    '<button id="annotation-confirm-person" disabled title="只确认当前选中的真人三维框；其他框保持忽略">确认选中真人</button>' +
    '<button id="annotation-revoke-person" disabled title="撤销本帧全部真人对象确认；保留原整帧复核">撤销真人确认</button>' +
    '<button id="annotation-confirm-review" disabled title="需要核对整帧所有人员/车及误框">本帧完整复核</button><button id="annotation-revoke-review" disabled>撤销整帧确认</button>' +
    '<span id="annotation-review-status">等待加载帧</span>';
  document.body.appendChild(bar);
  const reviewer = bar.querySelector('#annotation-reviewer');
  const confirmButton = bar.querySelector('#annotation-confirm-review');
  const personButton = bar.querySelector('#annotation-confirm-person');
  const revokePerson = bar.querySelector('#annotation-revoke-person');
  const revokeButton = bar.querySelector('#annotation-revoke-review');
  const status = bar.querySelector('#annotation-review-status');
  let busy = false, last = '', lastRefresh = 0;
  const world = () => window.editor?.data?.world;
  const ready = w => w && w.preloaded() && w.annotation.boxes && w.cameras.loaded() &&
    ['cam1','CAM01'].some(c => w.frameInfo.sceneMeta.camera?.includes(c) &&
      w.frameInfo.sceneMeta.calib?.camera?.[c] && w.cameras.getImageByName(c)?.complete &&
      w.cameras.getImageByName(c)?.naturalWidth > 0);
  const snapshot = w => JSON.stringify({scene:w.frameInfo.scene, frame:w.frameInfo.frame, annotation:w.annotation.toBoxAnnotations()});
  async function request(url, body) {
    const response = await fetch(url, body ? {method:'POST', body:JSON.stringify(body)} : {});
    if (!response.ok) throw new Error(await response.text());
    return response.headers.get('Content-Type')?.includes('application/json') ? response.json() : response.text();
  }
  personButton.addEventListener('click', async () => {
    const w = world(), box = window.editor?.selected_box;
    if (busy || !ready(w) || !w.annotation.boxes.includes(box) || box.obj_type !== 'Pedestrian') return;
    const current = snapshot(w), frame = JSON.parse(current), id = String(box.obj_track_id);
    if (!id || id === 'undefined' || id === 'null') { status.textContent = '请先给真人框设置唯一ID'; return; }
    if (!window.confirm(`确认选中框 ${id} 对应真人，并已核对三维位置、尺寸和朝向？其他未选中的框（包括椅子）不会作为正例或负例；不代表整帧已复核。`)) return;
    busy = true; personButton.disabled = true;
    try {
      const state = await request('/save_review_draft', frame);
      if (world() !== w || snapshot(w) !== current) throw new Error('帧或标签改变，请重新核对');
      await request('/review_person_objects', {scene:frame.scene, frame:frame.frame, object_ids:[id],
        label_sha256:state.label_sha256, reviewer:reviewer.value, acknowledge:true});
      if (world() !== w || snapshot(w) !== current) throw new Error('确认属于保存版本；当前已改变，请重新核对');
      w.annotation.resetModified(); window.editor.header.updateModifiedStatus();
      status.textContent = `真人框 ${id} 已确认；其他框忽略`;
      last = current; lastRefresh = Date.now() + 5000;
    } catch (error) { status.textContent = `真人未确认：${error.message}`; }
    finally { busy = false; }
  });
  revokePerson.addEventListener('click', async () => {
    const w=world();
    if (busy || !ready(w)) return;
    if (!window.confirm('撤销本帧全部真人对象确认？不删除框，不改原完整复核记录。')) return;
    busy=true;
    try {
      await request('/unreview_person_objects',{scene:w.frameInfo.scene,frame:w.frameInfo.frame,acknowledge:true});
      status.textContent='本帧真人对象确认已撤销';last='';lastRefresh=0;
    } catch(error) {status.textContent=error.message;}
    finally {busy=false;}
  });
  confirmButton.addEventListener('click', async () => {
    const w = world();
    if (busy || !ready(w)) return;
    const current = snapshot(w), frame = JSON.parse(current);
    if (!window.confirm(`确认已核对 ${frame.scene}/${frame.frame} 的 CAM01 前视人员/车是否穷尽，以及框的位置、尺寸、朝向？空框表示已确认该范围无人员/车。不能判断请取消，不要确认。本操作不确认全场景3D完整性。`)) return;
    busy = true; confirmButton.disabled = true;
    try {
      const state = await request('/save_review_draft', frame);
      if (world() !== w || snapshot(w) !== current) throw new Error('帧或标签已改变，请重新检查后确认');
      await request('/review_frame', {...frame, annotation:undefined, label_sha256:state.label_sha256,
                                     reviewer:reviewer.value, scope, acknowledge:true, exhaustive_within_scope:true});
      if (world() !== w || snapshot(w) !== current) {
        status.textContent = '确认绑定于已保存版本；当前帧或标签已变，请保存后重新复核';
        last = ''; lastRefresh = 0;
        return;
      }
      w.annotation.resetModified();
      window.editor.header.updateModifiedStatus();
      status.textContent = `${frame.scene}/${frame.frame} 已人工复核（仅前视人员/车）`;
      last = ''; lastRefresh = 0;
    } catch (error) { status.textContent = `未确认：${error.message}`; }
    finally { busy = false; }
  });
  revokeButton.addEventListener('click', async () => {
    const w = world();
    if (busy || !ready(w)) return;
    busy = true;
    try {
      await request('/unreview_frame', {scene:w.frameInfo.scene, frame:w.frameInfo.frame});
      status.textContent = '已撤销人工确认'; last = ''; lastRefresh = 0;
    } catch (error) { status.textContent = error.message; }
    finally { busy = false; }
  });
  setInterval(async () => {
    const w = world(), available = !!ready(w);
    confirmButton.disabled = busy || !available;
    const selected = window.editor?.selected_box;
    personButton.disabled = busy || !available || !w.annotation.boxes.includes(selected) || selected?.obj_type !== 'Pedestrian';
    revokeButton.disabled = busy || !available;
    revokePerson.disabled = busy || !available;
    document.documentElement.dataset.reviewEditorReady = String(available);
    document.documentElement.dataset.reviewTensorflowBackend = window.tf?.getBackend() || 'not-loaded';
    if (!available || busy) return;
    const current = snapshot(w);
    document.documentElement.dataset.reviewFrame = `${w.frameInfo.scene}/${w.frameInfo.frame}`;
    if (w.annotation.modified) { status.textContent = '有未保存编辑；当前画面未确认'; last = ''; return; }
    if (current === last && Date.now() - lastRefresh < 2000) return;
    last = current; lastRefresh = Date.now();
    try {
      const state = await request(`/review_state?scene=${encodeURIComponent(w.frameInfo.scene)}&frame=${encodeURIComponent(w.frameInfo.frame)}`);
      if (world() === w && snapshot(w) === current && !w.annotation.modified)
        status.textContent = `${state.frame} · 真人已确认 ${state.person_approved_object_ids?.length || 0} 个 · ${state.human_verified ? '整帧已复核' : '其他框可忽略'}`;
    } catch (error) { status.textContent = error.message; }
  }, 500);
})();
