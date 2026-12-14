function parts=axialParts(craft)
% Nose-to-tail geometry shared by the workshop and the flight renderer.
if isfield(craft,'AxialParts')
    parts=reshape(string(craft.AxialParts),1,[]);
    return
end
upper=["短油箱","短油箱","轨道发动机"];
if isfield(craft,'Lander'), upper="巡游着陆器"; end
parts=["返回舱",upper,"分离环","长油箱","长油箱","主发动机"];
end
