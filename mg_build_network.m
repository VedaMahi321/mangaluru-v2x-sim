function net = mg_build_network(osmFile, lat0, lon0)
% Parse an OSM XML file into a drivable directed road graph (SIMULATION use).
% Coordinates are local metres: x east, y north, origin (lat0, lon0).
% shortcut: regexp parser, ignores turn restrictions and lane counts; upgrade
% to roadNetwork("OpenStreetMap") if lane-level detail is needed.
txt = fileread(osmFile);

tk = regexp(txt,'<node\s+[^>]*?id="(\d+)"[^>]*?lat="([-\d.]+)"[^>]*?lon="([-\d.]+)"','tokens');
assert(~isempty(tk), 'No <node> elements found in %s', osmFile);
tk  = vertcat(tk{:});
ids = str2double(tk(:,1));  lat = str2double(tk(:,2));  lon = str2double(tk(:,3));
[X,Y] = ll2xy(lat, lon, lat0, lon0);

types = ["motorway","trunk","primary","secondary","tertiary","unclassified","residential","living_street", ...
         "motorway_link","trunk_link","primary_link","secondary_link","tertiary_link"];
kmh   = [ 80 60 50 40 35 30 25 15 50 40 35 30 30 ];   % assumed urban limits, not surveyed

wb = regexp(txt,'<way\s[^>]*>(.*?)</way>','tokens');
nW = numel(wb);
refs = cell(nW,1);  hw = strings(nW,1);  ow = strings(nW,1);
for i = 1:nW
    b = wb{i}{1};
    h = regexp(b,'<tag\s+k="highway"\s+v="([^"]+)"','tokens','once');
    if isempty(h) || ~any(types == string(h{1})), continue; end
    hw(i) = string(h{1});
    o = regexp(b,'<tag\s+k="oneway"\s+v="([^"]+)"','tokens','once');
    if ~isempty(o), ow(i) = string(o{1}); end
    if contains(b,'k="junction" v="roundabout"'), ow(i) = "yes"; end
    r = regexp(b,'<nd\s+ref="(\d+)"','tokens');
    refs{i} = str2double([r{:}]);
end
keep = find(hw ~= "");
assert(~isempty(keep), 'No drivable ways found.');

lens    = cellfun(@numel, refs(keep));
allRefs = [refs{keep}]';
[~,loc] = ismember(allRefs, ids);
cut     = [0; cumsum(lens(:))];
src = cell(numel(keep),1);  dst = src;  spd = src;
for q = 1:numel(keep)
    L = loc(cut(q)+1:cut(q+1));
    if numel(L) < 2 || any(L == 0), continue; end
    w = keep(q);
    a = L(1:end-1);  b = L(2:end);
    if ow(w) == "-1", [a,b] = deal(b,a); end
    if ~ismember(ow(w), ["yes","1","-1","true"])
        a2 = [a; b];  b2 = [b; a];          % two-way
    else
        a2 = a;  b2 = b;                    % one-way
    end
    src{q} = a2;  dst{q} = b2;
    spd{q} = repmat(kmh(types == hw(w))/3.6, numel(a2), 1);
end
src = vertcat(src{:});  dst = vertcat(dst{:});  vm = vertcat(spd{:});

[~,iu] = unique([src dst], 'rows', 'stable');   % tiles duplicate ways that cross their edges
src = src(iu);  dst = dst(iu);  vm = vm(iu);
len = hypot(X(dst)-X(src), Y(dst)-Y(src));
ok  = len > 0.5;                            % drop zero-length / self edges
src = src(ok);  dst = dst(ok);  vm = vm(ok);  len = len(ok);

used = unique([src; dst]);
[~,s2] = ismember(src, used);  [~,t2] = ismember(dst, used);
ET = table([s2 t2], len./vm, len, vm, 'VariableNames', {'EndNodes','Weight','Len','Vmax'});
G  = digraph(ET);

% Keep the largest strongly connected piece so every random trip is reachable.
bins = conncomp(G, 'Type', 'strong');
[~,big] = max(accumarray(bins(:),1));
keepN = find(bins == big);
H = subgraph(G, keepN);

E = H.Edges;
net.G    = H;
net.X    = X(used(keepN));   net.Y = Y(used(keepN));
net.eu   = E.EndNodes(:,1);  net.ev = E.EndNodes(:,2);
net.len  = E.Len;            net.vmax = E.Vmax;
net.hdg  = atan2(net.Y(net.ev)-net.Y(net.eu), net.X(net.ev)-net.X(net.eu));
net.lat0 = lat0;             net.lon0 = lon0;

fprintf('Road graph: %d nodes, %d directed edges, %.1f km of road (largest strong component)\n', ...
    numnodes(H), numedges(H), sum(net.len)/1000);
assert(numnodes(H) > 100, 'Road graph is too small; check the OSM box.');
end

function [x,y] = ll2xy(lat, lon, lat0, lon0)
x = (lon - lon0) * 111320 * cosd(lat0);
y = (lat - lat0) * 110574;
end
