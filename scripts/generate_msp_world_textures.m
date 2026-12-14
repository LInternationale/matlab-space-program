function files = generate_msp_world_textures()
%GENERATE_MSP_WORLD_TEXTURES Deterministic original world-pack bitmap assets.
% These are authored maps, not physical topography. File row 1 is north.
root=fileparts(fileparts(mfilename('fullpath')));
addpath(root);
folder=fullfile(root,'worlds','test-system','textures');
if ~isfolder(folder), mkdir(folder); end
[longitude,latitude]=meshgrid(linspace(-pi,pi,1025),linspace(pi/2,-pi/2,513));
directions=[reshape(cos(latitude).*cos(longitude),1,[]); ...
    reshape(cos(latitude).*sin(longitude),1,[]);reshape(sin(latitude),1,[])];
[types,colors]=msp.WorldSurface.sampleFixed(directions);
home=reshape(colors',[size(longitude) 3]);
mask=zeros(size(types),'uint8'); mask(types=="land")=1; mask(types=="ice")=2;
mask=reshape(mask,size(longitude));
writePair('home',home,mask);

for moon=1:2
    field=.5+.17*sin(4*longitude+moon).*cos(3*latitude) ...
        +.09*cos(11*longitude-2*latitude).*cos(latitude).^2 ...
        +.04*sin(23*longitude+7*latitude).*cos(latitude).^3;
    centres=[-.8 .2;.5 -.3;1.7 .55;-2.3 -.6;2.6 -.15;-.2 .95];
    for k=1:size(centres,1)
        lon=centres(k,1)+.4*(moon-1); lat=centres(k,2);
        separation=acos(max(-1,min(1, ...
            sin(latitude)*sin(lat)+cos(latitude)*cos(lat).*cos(longitude-lon))));
        radius=.09+.017*k;
        field=field-.13*exp(-(separation/(.8*radius)).^4) ...
            +.12*exp(-((separation-radius)/(.2*radius)).^2);
    end
    field=max(.12,min(.95,field));
    if moon==1, name='lith'; color=[.78 .81 .84]; else, name='vela'; color=[.94 .59 .34]; end
    bitmap=field.*reshape(color,1,1,3);
    writePair(name,bitmap,ones(size(field),'uint8'));
end
listing=dir(fullfile(folder,'*.png')); files=string(fullfile({listing.folder},{listing.name}));

    function writePair(name,bitmap,classification)
        bitmap(:,end,:)=bitmap(:,1,:); classification(:,end)=classification(:,1);
        imwrite(uint8(round(255*bitmap)),fullfile(folder,[name '-albedo.png']));
        imwrite(classification,fullfile(folder,[name '-mask.png']));
    end
end
