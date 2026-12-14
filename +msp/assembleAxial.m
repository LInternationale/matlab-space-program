function craft=assembleAxial(parts)
% Stack order is nose to tail. Each tank belongs to its engine's stage.
parts=reshape(string(parts),1,[]);
sep=find(parts=="分离环");
hasCapsule=any(parts=="返回舱");
if hasCapsule
    if parts(1)~="返回舱" || nnz(parts=="返回舱")~=1
        error('msp:Stack','返回舱必须唯一且位于箭体顶部。');
    end
else
    % The retained stage needs its own control module after booster separation.
    boundaries=[sep numel(parts)+1];
    if ~any(ismember(parts(1:boundaries(1)-1),["巡游着陆器","深空着陆器"]))
        error('msp:Stack','末级需要返回舱或着陆器。');
    end
    craft=msp.StackStages.compile(parts); return;
end
classic=numel(sep)==1 && sep>2 && sep<numel(parts) && parts(end)=="主发动机" && ...
    ismember(parts(sep-1),["轨道发动机","巡游着陆器"]) && ...
    all(ismember(parts(2:sep-2),["短油箱","长油箱"])) && ...
    all(ismember(parts(sep+1:end-1),["短油箱","长油箱"])) && ...
    sep+1<numel(parts) && (sep>3 || parts(sep-1)=="巡游着陆器");
if ~classic
    craft=msp.StackStages.compile(parts); return;
end
upper=parts(2:sep-1); lower=parts(sep+1:end);
lander=upper(end)=="巡游着陆器";
if ~lander && upper(end)~="轨道发动机"
    error('msp:Stack','分离环上方需要轨道发动机或自带推进系统的着陆器。');
end
if lower(end)~="主发动机"
    error('msp:Stack','一级底部需要主发动机。');
end
[a,da]=tanks(lower(1:end-1)); [b,db]=tanks(upper(1:end-1));
if a==0 || (~lander && b==0)
    error('msp:Stack','每台独立发动机上方至少需要一节燃料箱。');
end
sim=msp.Simulation(); craft=sim.Craft;
craft.Fuel1=a; craft.Dry1=300+da;
if lander
    craft=msp.LandingModule.install(craft);
    craft.Fuel2=craft.Fuel2+b; craft.Dry2=craft.Dry2+db;
else
    craft.Fuel2=b; craft.Dry2=140+db;
end
if craft.Fuel1>50000 || craft.Fuel2>20000
    craft=msp.StackStages.compile(parts); return;
end
craft.AxialParts=parts;
end
function [fuel,dry]=tanks(parts)
if any(~ismember(parts,["短油箱","长油箱"]))
    error('msp:Stack','发动机上方的轴向接口只接受燃料箱。');
end
fuel=700*sum(parts=="短油箱")+2500*sum(parts=="长油箱");
dry=40*sum(parts=="短油箱")+150*sum(parts=="长油箱");
end
