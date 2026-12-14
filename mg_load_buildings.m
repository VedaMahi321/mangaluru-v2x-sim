function bg = mg_load_buildings(osmFile, bbox, lat0, lon0, res)
% Rasterise OSM building footprints into a binary occupancy grid (res metres/cell)
% so line-of-sight between two vehicles can be tested by sampling along the line.
% Local metres: x east, y north, origin (lat0, lon0). SIMULATION use.
txt = fileread(osmFile);
tk  = regexp(txt,'<node\s+[^>]*?id="(\d+)"[^>]*?lat="([-\d.]+)"[^>]*?lon="([-\d.]+)"','tokens');
assert(~isempty(tk), 'No <node> elements found in %s', osmFile);
tk  = vertcat(tk{:});
ids = str2double(tk(:,1));
x   = (str2double(tk(:,3)) - lon0) * 111320 * cosd(lat0);
y   = (str2double(tk(:,2)) - lat0) * 110574;

xmin = (bbox(2)-lon0)*111320*cosd(lat0) - 50;  xmax = (bbox(4)-lon0)*111320*cosd(lat0) + 50;
ymin = (bbox(1)-lat0)*110574 - 50;             ymax = (bbox(3)-lat0)*110574 + 50;
nx = ceil((xmax-xmin)/res);  ny = ceil((ymax-ymin)/res);
bg = struct('grid', false(ny,nx), 'x0', xmin, 'y0', ymin, 'res', res, 'nx', nx, 'ny', ny);

wb = regexp(txt,'<way\s[^>]*>(.*?)</way>','tokens');
refs = {};
for i = 1:numel(wb)
    b = wb{i}{1};
    if ~contains(b,'k="building"'), continue; end
    r = regexp(b,'<nd\s+ref="(\d+)"','tokens');
    if numel(r) >= 4, refs{end+1,1} = str2double([r{:}]); end %#ok<AGROW>
end
assert(~isempty(refs), 'No buildings found in %s', osmFile);
lens = cellfun(@numel, refs);
[~,loc] = ismember([refs{:}]', ids);
cut = [0; cumsum(lens(:))];
for q = 1:numel(refs)
    l = loc(cut(q)+1:cut(q+1));
    if any(l == 0), continue; end
    px = x(l);  py = y(l);
    cs = max(1, floor((min(px)-xmin)/res)+1);  ce = min(nx, ceil((max(px)-xmin)/res));
    rs = max(1, floor((min(py)-ymin)/res)+1);  re = min(ny, ceil((max(py)-ymin)/res));
    if cs > ce || rs > re, continue; end
    [CC,RR] = meshgrid(cs:ce, rs:re);
    in = inpolygon(xmin+(CC-0.5)*res, ymin+(RR-0.5)*res, px, py);
    bg.grid(sub2ind([ny nx], RR(in), CC(in))) = true;
end
fprintf('Buildings: %d footprints, %.1f%% of the %.1f x %.1f km grid covered\n', ...
    numel(refs), 100*mean(bg.grid,'all'), nx*res/1000, ny*res/1000);
end
