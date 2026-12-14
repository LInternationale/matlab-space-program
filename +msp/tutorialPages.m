function pages=tutorialPages()
%TUTORIALPAGES Shared lessons for inline guidance and Help.
% Columns: instruction, highlighted component, completion event, and optional
% reading text when the control is disabled or has only one choice.
pages=[ ...
    page("assembly","火箭 · 发射准备",[
    "右侧发射检查列出了起飞质量、推重比和燃料。","MissionDetailsArea","read",""
    "点「前往发射台」使用当前设计。想先改火箭，可以打开「装配」。","LaunchButton","launch",""]);
    page("parts","装配 · 零件装配",[
    "从零件架拖一个部件到箭体接口，松开后装上它。返回舱或末级着陆器可以担任控制舱。","msp-workshop-rack","part-inserted",""
    "选中油箱或着陆器，再拖动燃料滑块调整装载量。如果箭体上没有储箱，可先从零件架添加。","msp-part-fuel","fuel-edited",""]);
    page("workshopLocked","装配 · 飞行期间",[
    "飞行期间装配间已锁定。飞行结束后，可以从报告返回装配间修改设计。","msp-workshop-notice","read",""]);
    page("config","装配 · 质量与预设",[
    "在载荷栏输入一个新的质量，按 Enter 确认。","PayloadField","payload-edited",""
    "点击「应用火箭配置」装载改动。","ApplyCraftButton","applycraft",""]);
    page("pad","发射台",[
    "点击「稳定」选择起飞时的姿态辅助。","SASModeButton1","sas-hold",""
    "按 Enter 或点击发射按钮点火。","StageButton","launch",""]);
    page("flight","飞行视图",[
    "点「暂停」或按 P 切换飞行状态。","PauseButton","pause-toggled",""
    "在视图菜单中选择轨道地图，或按 M。","ViewDropDown","map-opened",""]);
    page("map","轨道地图",[
    "在镜头菜单选择另一个地图焦点，例如航天器或天体。","CameraDropDown","map-focus",""
    "点击飞行镜头标题栏的 − 或 +，收起或展开小窗。","msp-camera-toggle","camera-toggled",""]);
    page("missions","任务",[
    "在任务列表中切换任务，查看对应的检查点。","mission-select","mission-select","这里显示当前任务。手动接管后可以更换任务。"
    "飞行达到任务条件后，检查点会标记完成。","mission-steps","read",""]);
    page("nodes","机动 · 节点编辑",[
    "在「距离节点」输入新的等待秒数，按 Enter 确认。","plan-delay","plan-delay","「距离节点」表示距机动开始的秒数，进入可规划的轨道后可以编辑。"
    "设置所需的速度增量，然后点击建立或更新节点。","plan-build","plan-build","建立或更新节点会暂停飞行。进入可规划的轨道后可以使用此按钮。"]);
    page("transfer","转移",[
    "在目标列表切换天体，指定要计算转移窗口的目的地。","msp-transfer-target","transfer-target","目标列表显示本世界的天体。单天体世界没有可供转移的目标卫星。"
    "点击「搜索转移窗口」，查看当前条件下的搜索结果。","msp-transfer-search","transfer-searched","搜索转移窗口需要合适的目标和大气外稳定轨道。"]);
    page("world","天体",[
    "在天体列表选择另一个天体，打开它的档案。","msp-world-body","world-selected","天体列表显示当前世界唯一的天体。"
    "天体档案列出了半径、引力和大气条件，可用于规划飞越或着陆。","msp-world-facts","read",""]);
    page("management","飞行管理",[
    "「轨道练习」可从装配间或飞行报告载入。练习从暂停状态开始。","OrbitPracticeButton","read",""
    "F5 快速保存当前进度，F9 恢复最近一次快存。","quicksave","read",""]);
    page("log","日志",[
    "飞行事件记录最近的点火、分级和接地。","EventsArea","read",""
    "执行日志记录自动任务的指令和执行结果。","mission-execution-log","read",""]);
    page("orbitdeck","轨道仪表",[
    "手动机动的点火倒计时以节点为准。节点时刻过后，标题变为「节点已过」。","ForecastTimeValue","read",""
    "预计剩余燃烧时间表示执行节点还需点火多久。切换侧栏页面后，预报仍然可见。","ForecastBurnValue","read",""
    "预报详情对照原轨道与预计轨道的远点、近点和倾角。","ForecastApoapsisValue","read",""
    "把「机动规划」右侧的拨杆拨到「着陆」，查看地表速度和制动余量。","deck-mode-switch","landing-selected",""]);
    page("landing","着陆仪表",[
    "着陆仪表显示离地高度、地表速度和制动余量。","msp-landing-state","read",""
    "「地速反向」让飞船朝地表相对速度的反方向转动，油门仍由你控制。","SASGroundButton","read",""]);
    page("debrief","飞行报告",[
    "报告汇总了本次飞行的最高高度、接地速度和任务结果。","DebriefDetails","read",""
    "点「同设计再飞一次」重试；想修改设计也可以返回装配间。","RetryButton","reset",""]) ];
end

function item=page(id,title,steps)
item=struct('Id',id,'Title',title,'Steps',steps);
end
