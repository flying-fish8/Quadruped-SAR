/* Local operator desk. Model text is rendered as text and never executes commands. */
'use strict';
(async () => {
  const $ = id => document.getElementById(id);
  const action = {navigate:'前往',search:'定点搜索',prioritize:'提高搜索优先级',resume:'恢复自主搜救',cancel:'取消指派',skill:'抬腿并恢复步态'};
  const state = {proposed:'待人工确认',queued:'等待控制器校验',running:'执行中',succeeded:'已完成',failed:'执行失败',rejected:'控制器拒绝',cancelled:'已取消',expired:'已过期'};
  const reason = {
    no_observed_route:'当前在线地图没有可用路径', no_eligible_robot:'没有机器人满足此任务条件',
    unknown_region:'区域未标注或尚未观测', unknown_robot:'未知机器人', invalid_action:'未知任务类型',
    skill_clearance:'本机检测到净空或支撑不足', skill_unavailable:'此机器人未启用高级技能',
    skill_not_allowlisted:'该动作暂不开放指派', search_turn_clearance:'观察点转身净空不足',
    command_link_lost:'指挥连接中断，已解除指派', peer_radio_stale:'队友通信过期',
    controller_stale:'控制器观测过期', controller_unavailable:'控制器保护中',
    model_network_error:'无法连接模型服务，请检查网络和 API 地址',
    model_timeout:'模型请求超时，请稍后重试',
    model_insufficient_balance:'模型账户余额不足或 API 额度耗尽',
    model_rate_limited:'模型请求被限流，请稍后重试',
    model_request_format:'模型服务拒绝了请求格式，请检查模型和供应商参数',
    model_reasoning_history:'供应商要求完整思考历史，请重置聊天后重试或关闭思考',
    model_authentication:'模型鉴权失败，请检查 API Key 和账户权限',
    model_endpoint_or_model:'模型或 API 端点不存在',
    model_server_error:'模型供应商服务端异常，请稍后重试',
    model_http_error:'模型供应商返回未预期的 HTTP 状态',
    model_configuration_missing_or_invalid:'模型 API 配置缺失或无效',
    model_output_truncated:'模型输出达到长度限制，请缩短需求或调整模型参数',
    model_empty_response:'模型没有返回可读内容',
    model_response_too_large:'模型回复超过大小限制',
    model_tool_round_limit:'模型连续调用工具超出本轮上限',
    model_invalid_tool_call:'模型的工具请求格式不正确',
    model_busy:'上一条消息仍在处理',
    command_service_disconnected:'无法连接本地指挥面板，请检查仿真进程',
    command_service_response:'本地指挥面板返回了无效响应',
    model_invalid_response:'模型回复格式错误', autonomy_requested:'已交回自主搜救',
    controller_accepted:'控制器已接受', arrived_and_held:'已抵达并保持', camera_sweep_complete:'已完成环视',
    skill_and_gait_complete:'动作完成，已恢复普通步态', controller_no_receipt:'未收到控制器回执',
    request_deadline:'指派过期', operator_cancel:'操作员已取消，已交回自主搜救', simulation_ended:'本轮仿真已结束',
    skill_in_progress:'动作进行中，请先取消并检查保护状态',
    operator_cancel_skill_emergency:'动作已取消，安全停机等待人工处置',
    frontier_weight_set:'已提高指定区域的前沿排序', priority_window_complete:'区域优先窗口已结束',
    label_requires_observed_free_cell:'标注点需要有空闲观测', cancelled:'已取消', robot_busy:'机器人已有指派'
  };
  let session, coordinates, refreshed = '', polling = false;
  const feedback = text => { $('ai-feedback').textContent = reason[text] || text || ''; };
  const formatPoint = point => point.map(v=>v.toFixed(2)).join(', ') + ' m';
  async function fetchJSON(path, data) {
    const options={cache:'no-store'};
    if(data!==undefined)Object.assign(options,{method:'POST',headers:{
      'Content-Type':'application/json','X-SAR-Session':session.token},body:JSON.stringify(data)});
    let response, output;
    try {response=await fetch('/ai/'+path,options);}
    catch {throw Error('command_service_disconnected');}
    try {output=await response.json();}
    catch {throw Error('command_service_response');}
    if(!response.ok){
      const error=Error(output.error || '指挥服务不可用');
      error.trace=output.request_id;
      error.http=output.upstream_status;
      throw error;
    }
    return output;
  }
  function inline(node,text){
    // Render a small Markdown subset as DOM nodes. Raw HTML stays plain text.
    const pattern=/\*\*([^*\n]+)\*\*|`([^`\n]+)`|\[([^\]\n]+)\]\((https?:\/\/[^\s)]+)\)|\*([^*\n]+)\*/g;
    let tail=0;
    for(const match of text.matchAll(pattern)){
      node.append(text.slice(tail,match.index));
      const item=document.createElement(match[1]?'strong':match[2]?'code':match[3]?'a':'em');
      item.textContent=match[1]||match[2]||match[3]||match[5];
      if(match[4]){
        item.href=match[4];
        item.target='_blank';
        item.rel='noopener noreferrer';
      }
      node.append(item);
      tail=match.index+match[0].length;
    }
    node.append(text.slice(tail));
  }
  function markdown(parent,text){
    let list=null,block=null;
    for(const line of text.split(/\r?\n/)){
      if(line.startsWith('```')){
        if(block){block=null;continue;}
        list=null;
        block=document.createElement('pre');
        parent.append(block);
        continue;
      }
      if(block){block.append(line+'\n');continue;}
      if(!line.trim()){list=null;continue;}
      const bullet=line.match(/^\s*([-*+] |\d+[.)] )(.+)$/);
      if(bullet){
        const tag=/^\d/.test(bullet[1])?'OL':'UL';
        if(list?.tagName!==tag){list=document.createElement(tag);parent.append(list);}
        const item=document.createElement('li');
        inline(item,bullet[2]);list.append(item);
        continue;
      }
      list=null;
      const heading=line.match(/^#{1,6}\s+(.+)$/);
      const paragraph=document.createElement(heading?'h4':'p');
      inline(paragraph,heading?heading[1]:line.replace(/^>\s?/,''));
      parent.append(paragraph);
    }
  }
  function message(kind, content) {
    const labels={user:'我',chat:'对话',status:'状态汇报',suggestion:'任务建议',error:'错误'};
    const row=document.createElement('article');
    row.className='ai-message ai-'+kind;
    const label=document.createElement('strong');
    label.className='ai-message-kind';
    label.textContent=labels[kind]||labels.chat;
    row.append(label);
    if(kind==='user'||kind==='error'){
      const text=document.createElement('p');
      text.textContent=content;
      row.append(text);
    }else markdown(row,content);
    $('ai-chat').append(row);
    while($('ai-chat').children.length>20)$('ai-chat').firstElementChild.remove();
    $('ai-chat').scrollTop=$('ai-chat').scrollHeight;
  }
  function displayError(error){
    const detail=(reason[error.message]||error.message)+(error.http?' · HTTP '+error.http:'')+
      (error.trace?' · 日志编号 '+error.trace:'');
    message('error',detail);
    feedback('');
  }
  function button(label, path, task) {
    const control=document.createElement('button');
    control.type='button';
    control.textContent=label;
    if(path==='confirm')control.className='primary';
    control.onclick=async ()=>{
      control.disabled=true;
      try {
        const result=await fetchJSON(path,{id:task.id});
        feedback(reason[result.reason] || state[result.state]);
        await poll();
      } catch(error) {
        feedback(error.message);
      } finally {
        control.disabled=false;
      }
    };
    return control;
  }
  function render(tasks,regions){
    $('ai-tasks').replaceChildren(...tasks.slice().reverse().map(t=>{
      const row=document.createElement('article'), summary=document.createElement('p');
      row.dataset.state=t.state;
      const preview=t.target?' · '+formatPoint(t.target):'';
      const evidence=t.receipt?' · 仿真 '+t.receipt.time.toFixed(1)+' s · '+formatPoint(t.receipt.pose):'';
      const ranked=t.state==='proposed' && t.candidates?.length>1?
        '\n候选估算 '+t.candidates.map(r=>r.robot+' '+r.score+' s').join(' / '):'';
      summary.textContent=t.robot+' · '+action[t.action]+preview+' · '+state[t.state]+
          (t.reason?' · '+(reason[t.reason]||t.reason):'')+evidence+ranked;
      const badge=document.createElement('strong');
      badge.className='ai-message-kind';
      badge.textContent=t.state==='proposed'?'待确认提案':t.receipt?'控制器回执':'派发状态';
      row.append(badge,summary);
      if(t.state==='proposed')row.append(button('确认执行','confirm',t),button('丢弃','cancel',t));
      if(t.state==='running'&&['navigate','search','skill','prioritize'].includes(t.action))
        row.append(button('取消指派','cancel',t));
      return row;
    }));
    if(!tasks.length)$('ai-tasks').textContent='暂无指派';
    const directions={north:'北区',south:'南区',east:'东区',west:'西区',center:'中央'};
    $('ai-regions').textContent=regions.length?'在线区域 '+regions.map(r=>directions[r.name]||r.name).join('、'):'等待地图观测';
    window.navigationCommandMap.update(regions,tasks);
  }
  async function poll(){
    if(polling)return;
    polling=true;
    try {
      const data=await fetchJSON('state');
      const signature=JSON.stringify([data.tasks,data.regions.map(({name,point,source})=>({name,point,source}))]);
      if(signature!==refreshed){render(data.tasks,data.regions);refreshed=signature;}
    } catch { /* A temporary dashboard outage does not affect Webots autonomy. */ }
    finally {polling=false;}
  }
  try {session=await fetchJSON('session');}
  catch {return;}
  $('ai-panel').hidden=false;
  $('ai-link').hidden=false;
  $('ai-backend').textContent=session.backend==='mock'?'离线 Mock':session.model?'API · '+session.model:'API 模型未配置';
  $('dashboard-access').textContent='已启用 AI 指挥。提案经人工确认后，由 Webots 控制器校验和执行。';
  $('ai-form').onsubmit=async event=>{
    event.preventDefault();
    const input=$('ai-message'), text=input.value.trim();
    if(!text||$('ai-send').disabled)return;
    message('user',text);input.value='';$('ai-send').disabled=true;$('ai-reset').disabled=true;
    feedback('正在查询或生成提案');
    try {
      const result=await fetchJSON('chat',{message:text});
      message(result.kind||'chat',result.validation.length && !result.proposals.length
        ? result.validation.map(e=>reason[e]||e).join(' · ') : result.reply);
      const notes=result.validation.map(e=>reason[e]||e).join(' · ');
      feedback(result.proposals.length?'提案待确认，机器人尚未收到指派。'+(notes?' '+notes:''):'');
      await poll();
    } catch(error){displayError(error);}
    finally {$('ai-send').disabled=false;$('ai-reset').disabled=false;}
  };
  $('ai-examples').onclick=event=>{
    const prompt=event.target.dataset.prompt;
    if(!prompt||$('ai-send').disabled)return;
    $('ai-message').value=prompt;
    $('ai-form').requestSubmit();
  };
  $('ai-reset').onclick=async()=>{
    $('ai-reset').disabled=true;
    try{
      await fetchJSON('reset',{});
      $('ai-chat').replaceChildren();
      feedback('聊天已重置，已确认任务继续执行');
    }catch(error){displayError(error);}
    finally{$('ai-reset').disabled=false;}
  };
  $('ai-pick').onclick=()=>{
    $('ai-coordinate').textContent='点击在线地图中的空地。';
    window.navigationCommandMap.pick(point=>{
      coordinates=point;
      $('ai-coordinate').textContent=formatPoint(point);
      $('ai-save-label').disabled=false;
    });
    $('map').scrollIntoView({block:'nearest'});
  };
  $('ai-label-form').onsubmit=async event=>{
    event.preventDefault();
    if(!coordinates)return;
    try {
      const label=await fetchJSON('label',{name:$('ai-label-name').value,point:coordinates});
      $('ai-coordinate').textContent='已保存「'+label.name+'」';
      $('ai-label-name').value='';coordinates=null;$('ai-save-label').disabled=true;
      await poll();
    } catch(error){feedback(error.message);}
  };
  await poll();setInterval(poll,900);
})();
