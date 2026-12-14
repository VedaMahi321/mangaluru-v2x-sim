function [iOut,jOut,kcOut] = mg_pick_event(X,Y,V,H,vtype,dt)
% Two-wheeler conflict (centres < 3 m after a real approach) where V2X warns >= 3 s before
% closest approach and radar warns <= 1.5 s before (or never). If none, the largest V2X lead found.
bestLead = -inf;  pick = [];
for i = find(vtype(:)' == 2)
    D = hypot(X - X(i,:), Y - Y(i,:));  D(i,:) = inf;
    [dmin,kcAll] = min(D, [], 2);
    for j = find(dmin' <= 3 & kcAll' > 45)
        kc = kcAll(j);
        if D(j,kc-25) < 25 || V(i,kc-25) < 3, continue; end
        kR = NaN;  kV = NaN;
        for k = kc-40:kc
            [~,rw,vw] = mg_warn_state(X,Y,V,H,i,j,k);
            if rw && isnan(kR), kR = k; end
            if vw && isnan(kV), kV = k; end
        end
        if isnan(kV), continue; end
        lv = (kc-kV)*dt;  lr = (kc-kR)*dt;
        if lv > bestLead, bestLead = lv;  pick = [i j kc]; end
        if lv >= 3 && (isnan(lr) || lr <= 1.5)
            pick = [i j kc];  bestLead = lv;  break
        end
    end
    if bestLead >= 3 && ~isempty(pick) && (pick(1) == i), break; end
end
assert(~isempty(pick), 'No suitable conflict found in the traffic log; re-run mg_traffic_sim.');
fprintf('Event chosen for demonstration (V2X lead %.1f s); not a typical event.\n', bestLead);
iOut = pick(1);  jOut = pick(2);  kcOut = pick(3);
end
