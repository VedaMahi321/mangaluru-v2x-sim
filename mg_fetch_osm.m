function f = mg_fetch_osm(~, bbox, outFile, nT)
% Download OpenStreetMap data for a box from the main OSM API using curl.
%   bbox    [south west north east] in degrees
% The OSM API caps each request, so the box is fetched as nT x nT tiles and
% concatenated (ways crossing tile edges appear twice; mg_build_network removes
% the duplicate edges). The first argument is unused (kept so old calls work).
% Overpass was dropped: it answers 406 / times out from this network.
% nT = 1 gives one single, valid OSM XML document (what Site Viewer's 'Buildings' option needs);
% nT > 1 concatenates several documents, fine for mg_build_network/mg_load_buildings but not for Site Viewer.
if nargin < 4, nT = 2; end
S = linspace(bbox(1), bbox(3), nT+1);  W = linspace(bbox(2), bbox(4), nT+1);
parts = strings(nT*nT,1);  n = 0;
for i = 1:nT
    for j = 1:nT
        n = n + 1;
        tf = [tempname '.osm'];
        url = sprintf('https://api.openstreetmap.org/api/0.6/map?bbox=%.6f,%.6f,%.6f,%.6f', W(j), S(i), W(j+1), S(i+1));
        hdr = '';
        if nT == 1, hdr = '-H "Accept: application/json" '; end   % single tile = Site Viewer file: JSON, the format the NITK GUI's working .osm uses
        cmd = sprintf('curl.exe -s -L -f --max-time 180 %s-A "NITK-V2X-sim/1.0" -o "%s" "%s"', hdr, tf, url);
        [status,msg] = system(cmd);
        assert(status == 0 && isfile(tf), 'Tile %d failed (curl status %d) %s', n, status, strtrim(msg));
        parts(n) = string(fileread(tf));  delete(tf);
        fprintf('  tile %d/%d ok (%.1f MB)\n', n, nT*nT, strlength(parts(n))/1e6);
    end
end
txt = join(parts, newline);
fid = fopen(outFile,'w');  fwrite(fid, unicode2native(char(txt),'UTF-8'), 'uint8');  fclose(fid);
f = outFile;
fprintf('Saved %s (%.1f MB)\n', f, dir(f).bytes/1e6);
end
