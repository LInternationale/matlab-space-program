function panel=axialWorkshop(tabs,current,world,onDone,onPreview,renderer,onAction,app)
if nargin<7, onAction=[]; end
parts=msp.axialParts(current);
catalog=msp.StackStages.catalog();
fuel=capacity(parts);
if isfield(current,'AxialFuel'), fuel=current.AxialFuel; end
initialFuel=fuel;
hasDesign=nargin>=8;
if hasDesign
    panel=app.WorkshopPartsTab;
    rack=app.WorkshopRack;
else
    panel=uitab(tabs,'Title','装配','Tag','msp-axial-workshop');
    g=uigridlayout(panel,[8 2],'ColumnWidth',{'1x','1x'}, ...
        'RowHeight',{20,'2x','1x',26,28,26,38,26},'RowSpacing',3,'Padding',[6 6 6 6]);
    title=uilabel(g,'Text','零件架 · 拖出安装，拖回拆除'); title.Layout.Column=[1 2];
    rack=uigridlayout(g,[2 5],'Padding',[0 0 0 0],'ColumnSpacing',2,'RowSpacing',2);
    rack.Tag='msp-workshop-rack'; rack.Layout.Column=[1 2];
end
setappdata(panel,'PartsRack',rack);
ids=["返回舱","短油箱","长油箱","轨道发动机","巡游着陆器","分离环","主发动机","重型助推级","转移上面级","深空着陆器"];
cards=gobjects(1,numel(ids)); thumbnails=gobjects(0);
for j=1:numel(ids)
    id=ids(j);
    if hasDesign
        card=app.("WorkshopPartCard"+j);
        label=app.("WorkshopPartLabel"+j);
    else
        card=uigridlayout(rack,[2 1],'Padding',[1 1 1 1],'RowHeight',{'1x',17},'RowSpacing',0);
        label=uilabel(card,'Text',id,'FontSize',10,'HorizontalAlignment','center');
        label.Layout.Row=2;
    end
    setappdata(card,'RackPart',id);
    cards(j)=card;
    index=find(catalog.Id==id,1);
    if ~isempty(index)
        label.Tooltip=sprintf('干质量 %.0f kg · 推进剂 %.0f kg · 推力 %.0f kN', ...
            catalog.Dry(index),catalog.Fuel(index),catalog.Thrust(index)/1000);
    end
end
actions=["上移","下移","移除"];
if hasDesign
    list=app.WorkshopStackList;
    actionButtons=[app.WorkshopAction1 app.WorkshopAction2 app.WorkshopAction3];
    fuelLabel=app.WorkshopFuelLabel; tank=app.WorkshopFuelSlider;
    clearButton=app.WorkshopClear; status=app.WorkshopStatus; revert=app.WorkshopRevert;
else
    list=uilistbox(g,'Tag','msp-workshop-list','Items',{}); list.Layout.Column=[1 2];
    buttons=uigridlayout(g,[1 3],'Padding',[0 0 0 0]); buttons.Layout.Column=[1 2];
    actionButtons=gobjects(1,numel(actions));
    for k=1:numel(actions), actionButtons(k)=uibutton(buttons,'Text',actions(k)); end
    fuelLabel=uilabel(g,'Text','燃料');
    tank=uislider(g,'Limits',[0 1],'MajorTicks',[],'MinorTicks',[],'Tag','msp-part-fuel');
    clearButton=uibutton(g,'Text','清空草稿'); clearButton.Layout.Column=[1 2];
    status=uilabel(g,'WordWrap','on'); status.Layout.Column=[1 2];
    revert=uibutton(g,'Text','撤销本次装配'); revert.Layout.Column=[1 2];
end
list.ValueChangedFcn=@(~,~)refresh(selected());
for k=1:numel(actions)
    name=actions(k);
    actionButtons(k).ButtonPushedFcn=@(~,~)editStack(name);
end
tank.ValueChangingFcn=@(~,event)showFuel(event.Value);
tank.ValueChangedFcn=@editFuel;
clearButton.ButtonPushedFcn=@(~,~)editStack("clear");
revert.ButtonPushedFcn=@(~,~)onDone([]);
setappdata(panel,'SetRackVisible',@setRackVisible);
setappdata(panel,'InsertAt',@insertAt);
setappdata(panel,'SelectPart',@refresh);
setappdata(panel,'RemoveBranch',@removeBranch);
setappdata(panel,'MoveBranch',@moveBranch);
setappdata(panel,'PrefixSequence',@prefixSequence);
    function setRackVisible(visible)
        hasThumbnails=~isempty(thumbnails);
        if visible==hasThumbnails, return; end
        if ~visible
            if hasDesign
                for ax=thumbnails, delete(ax.Children); end
            else
                delete(thumbnails);
            end
            thumbnails=gobjects(1,0);
            return
        end
        % Create part meshes only while the rack is visible.
        for k=1:numel(cards)
            if hasDesign
                ax=app.("WorkshopPartAxes"+k);
                renderer.rackModel(ax,ids(k),true);
            else
                ax=uiaxes(cards(k)); ax.Layout.Row=1;
                renderer.rackModel(ax,ids(k));
            end
            thumbnails(end+1)=ax;
        end
    end
    function values=capacity(ids)
        [known,index]=ismember(ids,catalog.Id);
        values=zeros(size(ids)); values(known)=catalog.Fuel(index(known));
    end
    function showFuel(value)
        fuelLabel.Text=sprintf('燃料  %.0f / %.0f kg',value,tank.Limits(2));
    end
    function editFuel(~,~)
        i=selected(); if i<1 || capacity(parts(i))==0, return; end
        fuel(i)=round(tank.Value); refresh(i);
        if ~isempty(onAction), onAction("fuel-edited"); end
    end
    function seq=prefixSequence(index)
        seq=msp.StagingSequence.draft(parts(1:index-1));
    end
    function moveBranch(index,slot)
        if index<1 || index>numel(parts) || slot<1 || slot>index, return; end
        tail=parts(index:end); head=parts(1:index-1);
        fuel=fuel([1:slot-1,index:numel(parts),slot:index-1]);
        parts=[head(1:slot-1),tail,head(slot:end)];
        refresh(slot);
    end
initial=parts; candidate=[]; refresh(1);
    function removeBranch(index)
        if index<1 || index>numel(parts), return; end
        fuel=fuel(1:index-1); parts=parts(1:index-1); refresh(numel(parts));
    end
    function insertAt(slot,id)
        if slot<1 || slot>numel(parts)+1, return; end
        fuel=[fuel(1:slot-1),capacity(string(id)),fuel(slot:end)];
        parts=[parts(1:slot-1),string(id),parts(slot:end)];
        refresh(slot);
        if ~isempty(onAction), onAction("part-inserted"); end
    end
    function i=selected()
        i=list.Value; if isempty(i), i=0; end
    end
    function editStack(action)
        i=selected();
        switch action
            case "clear", fuel=zeros(1,0); parts=strings(1,0); i=0;
            case "移除", if i>0, fuel=fuel(1:i-1); parts=parts(1:i-1); end
            case "上移", if i>1, fuel([i-1 i])=fuel([i i-1]); parts([i-1 i])=parts([i i-1]); i=i-1; end
            case "下移", if i>0 && i<numel(parts), fuel([i i+1])=fuel([i+1 i]); parts([i i+1])=parts([i+1 i]); i=i+1; end
        end
        refresh(i);
    end
    function refresh(i)
        n=numel(parts); i=min(i,n);
        list.ItemsData=[]; list.Items=cellstr(compose('%02d',(1:n)')+"  "+parts(:)); list.ItemsData=1:n;
        if i>0, list.Value=i; end
        tank.Value=0; tank.Limits=[0 1]; tank.Enable='off'; fuelLabel.Text='无储箱';
        if i>0 && capacity(parts(i))>0
            tank.Limits=[0 capacity(parts(i))]; tank.Value=fuel(i); tank.Enable='on'; showFuel(fuel(i));
        end
        try
            candidate=msp.assembleAxial(parts); candidate.PayloadMass=current.PayloadMass;
            candidate.AxialFuel=fuel;
            if isfield(candidate,'StackStages')
                cuts=[0 find(parts=="分离环")];
                for k=1:numel(candidate.StackStages)
                    last=candidate.StackStages(k).End;
                    first=cuts(find(cuts<last,1,'last'))+1;
                    candidate.StackStages(k).Fuel=sum(fuel(first:last));
                end
                candidate=msp.StackStages.window(candidate,1);
            else
                cut=find(parts=="分离环",1);
                candidate.Fuel1=sum(fuel(cut+1:end)); candidate.Fuel2=sum(fuel(1:cut-1));
            end
            model=msp.Simulation(world,candidate); t=model.telemetry();
            seq=msp.StagingSequence.describe(model.snapshot());
            setappdata(panel,'DraftSequence',seq);
            status.Tooltip=strjoin(string({seq.Rows.Name}),' → ');
            thrust=candidate.Thrust1;
            if isfield(candidate,'StackStages') && ~isempty(candidate.StackStages), thrust=candidate.StackStages(1).Thrust; end
            status.Text=sprintf('起飞质量 %.0f kg    满推重比 %.2f    真空 Δv %.0f m/s',t.mass,thrust/(t.mass*world.Mu/world.Radius^2),t.deltaV);
            setappdata(panel,'DraftError',"");
        catch ex
            setappdata(panel,'DraftSequence',msp.StagingSequence.draft(parts));
            candidate=[]; status.Text=ex.message; setappdata(panel,'DraftError',string(ex.message));
        end
        setappdata(panel,'DraftCraft',candidate);
        onPreview(parts,i,~isequal(parts,initial) || ~isequal(fuel,initialFuel));
    end
end
