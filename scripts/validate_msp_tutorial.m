function validate_msp_tutorial()
%VALIDATE_MSP_TUTORIAL Exercise first visits, real controls, replay and persistence.
root=fileparts(fileparts(mfilename('fullpath'))); addpath(root);
profile=tempname; mkdir(profile);
previous=getenv('MSP_TUTORIAL_DIR'); setenv('MSP_TUTORIAL_DIR',profile);
restore=onCleanup(@()restoreProfile(previous,profile));
before=findall(groot,'Type','figure','Tag','msp-tutorial');
worldFile=fullfile(root,'worlds','test-system','world.json');
app=msp.start(worldFile);
cleanup=onCleanup(@()deleteOwned(app));
assert(msp.StackStages.hasCapsule(app.Session.Model.Craft),'The return tutorial requires a capsule.');
fig=app.UIFigure;
banner=findall(fig,'Tag','msp-page-guide');
caption=findall(banner,'Tag','msp-guide-instruction');
ack=findall(banner,'Tag','msp-guide-ack');
assert(isempty(findall(banner,'Text','下一步')) && isempty(findall(banner,'Text','完成')));
skip=findall(banner,'Tag','msp-guide-skip');
open=findall(fig,'Tag','msp-open-tutorial');
assert(isequal(open,app.TutorialOpenButton) && isequal(open.Parent,app.ToolbarGrid));
assert(open.Layout.Column==numel(app.ToolbarGrid.ColumnWidth) && strcmp(open.Text,'帮助'));
assert(isempty(findall(fig,'Type','uibutton','Text','操作')));
assert(isequal(banner.Parent,app.HeaderGrid) && ...
    app.BrandLabel.Layout.Column+1==banner.Layout.Column && ...
    banner.Layout.Column+1==app.ClockLabel.Layout.Column);
assert(app.RootGrid.RowHeight{2}==0);
drawnow;
geometry=@()[getpixelposition(app.SceneGrid,true);getpixelposition(app.SideTabs,true); ...
    getpixelposition(app.DeckGrid,true);getpixelposition(app.ToolbarGrid,true)];
original=settledGeometry(geometry);
assert(strcmp(banner.Visible,'on') && contains(caption.Text,'发射检查'));
assert(isempty(setdiff(findall(groot,'Tag','msp-tutorial'),before)));
assert(strcmp(ack.Visible,'on') && strcmp(ack.Text,'我知道了') && ack.Layout.Column<skip.Layout.Column);
bannerRect=getpixelposition(banner,true);
for button=[ack skip]
    rect=getpixelposition(button,true);
    bottom=rect(2)-bannerRect(2);
    top=bannerRect(2)+bannerRect(4)-rect(2)-rect(4);
    assert(min(bottom,top)>=4 && abs(top-bottom)<=1, ...
        'Guide buttons should be centered with visible space above and below.');
end
app.Session.action('sas-hold');
assert(contains(caption.Text,'发射检查'),'An unrelated action advanced a reading step.');
press(ack);
assert(strcmp(ack.Visible,'off'));
press(ack); % A queued click from the previous step must be harmless.
assert(contains(caption.Text,'前往发射台') && app.Session.Screen=="assembly");
edges=findall(fig,'Tag','msp-guide-outline');
assert(numel(edges)==4 && all(strcmp({edges.Visible},'on')));
press(skip);
assert(strcmp(banner.Visible,'off') && all(strcmp({edges.Visible},'off')));
drawnow; assert(isequal(settledGeometry(geometry),original),'Dismissing the guide moved the flight deck.');

selectTab(app.SideTabs,app.MissionTab);
assert(contains(caption.Text,'零件架') && strcmp(ack.Visible,'off'));
workshop=findall(fig,'Tag','msp-axial-workshop');
insert=getappdata(workshop,'InsertAt'); insert(0,"短油箱");
assert(contains(caption.Text,'零件架'));
insert(1,"短油箱");
assert(contains(caption.Text,'燃料滑块') && strcmp(ack.Visible,'off'));
fuel=findall(workshop,'Tag','msp-part-fuel');
fuel.Value=fuel.Value-1; fuel.ValueChangedFcn(fuel,[]);
assert(strcmp(banner.Visible,'off'));
% Restore the untouched design through the workshop's normal revert control.
press(findall(workshop,'Text','撤销本次装配'));
config=ancestor(app.ApplyCraftButton,'uitab');
selectTab(config.Parent,config);
assert(contains(caption.Text,'载荷栏'));
payload=app.PayloadField.Value; app.PayloadField.Value=payload+10;
app.Session.change(app.Fuel1Field); pause(.35);
assert(contains(caption.Text,'载荷栏'),'A background refresh completed a control step.');
app.PayloadField.ValueChangedFcn(app.PayloadField,struct('Source',app.PayloadField));
awaitText(caption,'应用火箭配置');
press(app.ApplyCraftButton);
assert(app.Session.Model.Craft.PayloadMass==payload+10);
selectTab(app.SideTabs,app.CraftTab);
assert(strcmp(banner.Visible,'off'),'Returning to a visited tab restarted the guide.');

visits=dir(profile);
press(open);
help=setdiff(findall(groot,'Tag','msp-tutorial'),before);
assert(isscalar(help) && strcmp(help.Visible,'on'));
drawnow; assert(isequal(settledGeometry(geometry),original),'Opening Help moved the flight deck.');
library=findall(help,'Tag','msp-help-pages');
lessons=msp.tutorialPages();
orbitLesson=lessons([lessons.Id]=="orbitdeck");
assert(isequal(orbitLesson.Steps(1:3,2),["ForecastTimeValue";"ForecastBurnValue";"ForecastApoapsisValue"]));
assert(isequal(string(library.ItemsData(:)),[lessons.Id]'));
steps=findall(help,'Tag','msp-help-steps');
for lesson=lessons'
    library.Value=char(lesson.Id);
    library.ValueChangedFcn(library,[]);
    body=strjoin(string(steps.Value));
    for instruction=lesson.Steps(:,1)'
        assert(contains(body,instruction));
    end
end
assert(isequal({visits.name}, {dir(profile).name}),'Reading Help consumed unseen tutorials.');
library.Value='assembly'; library.ValueChangedFcn(library,[]);
press(findall(help,'Tag','msp-guide-replay'));
assert(strcmp(help.Visible,'off') && strcmp(banner.Visible,'on') && contains(caption.Text,'发射检查'));
drawnow; assert(isequal(settledGeometry(geometry),original),'Replaying the guide moved the flight deck.');
press(app.LaunchButton);
assert(app.Session.Screen=="launchpad" && contains(caption.Text,'姿态辅助'));
press(app.SASModeButton2);
assert(contains(caption.Text,'姿态辅助') && strcmp(ack.Visible,'off'));
press(app.SASModeButton1);
assert(contains(caption.Text,'Enter'));
press(app.LaunchButton);
assert(app.Session.Running && contains(caption.Text,'暂停'));
press(app.PauseButton); awaitText(caption,'视图菜单');
app.Session.key(struct('Key','m'),true); app.Session.key(struct('Key','m'),false);
awaitText(caption,'地图焦点');
toggle=findall(fig,'Tag','msp-camera-toggle');
press(toggle);
assert(contains(caption.Text,'地图焦点'),'The camera window completed the map-focus step.');
app.CameraDropDown.Value='craft'; app.CameraDropDown.ValueChangedFcn(app.CameraDropDown,[]);
assert(contains(caption.Text,'飞行镜头') && strcmp(ack.Visible,'off'));
press(toggle); assert(strcmp(banner.Visible,'off'));
selectTab(app.SideTabs,app.Session.PlannerPanel.Tab);
% At launch altitude the node controls are unavailable; both explanations
% can still be completed without changing the simulated orbit.
assert(strcmp(app.Session.PlannerPanel.DelayField.Enable,'off') && strcmp(ack.Visible,'on'));
press(ack);
assert(contains(caption.Text,'更新节点') && strcmp(ack.Visible,'on'));
press(ack); assert(strcmp(banner.Visible,'off'));
switchDeck(app,'landing'); switchDeck(app,'orbit');
assert(contains(caption.Text,'点火倒计时') && strcmp(ack.Visible,'on') && all(strcmp({edges.Visible},'on')));
press(ack);
assert(contains(caption.Text,'剩余燃烧时间') && strcmp(ack.Visible,'on') && all(strcmp({edges.Visible},'on')));
press(ack); assert(contains(caption.Text,'预报详情') && strcmp(ack.Visible,'on') && all(strcmp({edges.Visible},'on')));
press(ack);
assert(contains(caption.Text,'着陆') && strcmp(ack.Visible,'off'));
switchDeck(app,'landing');
assert(strcmp(app.ManeuverGuideGrid.Visible,'off') && strcmp(banner.Visible,'off'));
selectTab(app.SideTabs,app.Session.TransferPanel.Tab);
assert(contains(caption.Text,'目标列表'));
press(open);
selectTab(ancestor(library,'uitabgroup'),findall(help,'Type','uitab','Title','快捷问答'));
faq=findall(help,'Type','uitab','Title','快捷问答');
reply=findall(faq,'Type','uitextarea');
topics=["下一步","怎么起飞","怎么入轨","怎么返回","地图/机动","自动驾驶","存档/重开","常用按键"];
expected=["轨道地图","点火起飞","近地点","分离返回舱","机动节点","全自动执行","F5","Space"];
for k=1:numel(topics)
    press(findall(faq,'Type','uibutton','Text',topics(k)));
    assert(contains(strjoin(string(reply.Value)),expected(k)),'Missing FAQ answer for %s',topics(k));
end
prompt=findall(faq,'Type','uieditfield'); prompt.Value='如何添加轨道机动节点？';
press(findall(faq,'Type','uibutton','Text','发送'));
assert(contains(strjoin(string(reply.Value)),'添加机动节点'));
assert(app.Session.LastError=="");
delete(app); clear cleanup;
assert(~isgraphics(help));
second=msp.start(worldFile); cleanSecond=onCleanup(@()deleteOwned(second));
compactWidth=1024;
second.UIFigure.Position(3)=compactWidth; drawnow;
secondBanner=findall(second.UIFigure,'Tag','msp-page-guide');
assert(strcmp(secondBanner.Visible,'off'));
compactGeometry=@()getpixelposition(second.SceneGrid,true);
% The figure can report the new width before its grids finish resizing.
sceneWidth=compactWidth-sum(second.RootGrid.Padding([1 3]));
compact=settledGeometry(compactGeometry,sceneWidth);
selectTab(second.SideTabs,second.WorldTab);
drawnow;
assert(strcmp(secondBanner.Visible,'on') && isequal(settledGeometry(compactGeometry),compact));
compactBanner=getpixelposition(secondBanner,true); assert(compactBanner(3)>300);
world=second.Session.WorldInfo.BodySelector;
assert(numel(world.Items)>1,'The tutorial fixture needs more than one body.');
world.Value=world.ItemsData{end}; world.ValueChangedFcn(world,[]);
assert(contains(findall(secondBanner,'Tag','msp-guide-instruction').Text,'天体档案'));
press(findall(secondBanner,'Tag','msp-guide-ack'));
assert(isequal(settledGeometry(compactGeometry),compact));
clear cleanSecond restore;
end

function geometry=settledGeometry(measure,expectedWidth)
if nargin<2, expectedWidth=[]; end
drawnow;
geometry=measure(); started=tic; stable=tic;
while toc(stable)<.3 || (~isempty(expectedWidth) && abs(geometry(1,3)-expectedWidth)>1)
    pause(.05); drawnow;
    next=measure();
    if ~isequal(geometry,next)
        geometry=next; stable=tic;
    end
    assert(toc(started)<6,'The flight deck layout did not settle.');
end
end

function awaitText(label,part)
t=tic;
while ~contains(label.Text,part) && toc(t)<6, pause(.04); end
assert(contains(label.Text,part),'Missing guidance: %s',part);
end

function selectTab(group,tab)
group.SelectedTab=tab;
if ~isempty(group.SelectionChangedFcn), group.SelectionChangedFcn(group,[]); end
end

function switchDeck(app,mode)
control=app.Session.FlightDeck.ModeSwitch;
control.Value=mode;
control.ValueChangedFcn(control,struct('Source',control));
assert(strcmp(app.Session.FlightDeck.getMode(),mode));
end

function press(button)
button.ButtonPushedFcn(button,struct('Source',button));
end

function deleteOwned(app)
if isvalid(app), delete(app); end
end

function restoreProfile(previous,profile)
setenv('MSP_TUTORIAL_DIR',previous);
rmdir(profile,'s');
end
