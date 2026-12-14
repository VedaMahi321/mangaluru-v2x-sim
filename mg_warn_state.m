function [radarSees,radarWarn,v2xWarn,r,brg,clo] = mg_warn_state(X,Y,V,H,iE,iT,k)
% Noise-free state of the ego-target pair at sample k and what each method would do.
dx = X(iT,k)-X(iE,k);  dy = Y(iT,k)-Y(iE,k);  r = hypot(dx,dy);
c = cos(H(iE,k));  s = sin(H(iE,k));
brg = atan2d(-dx*s + dy*c, dx*c + dy*s);
dv = [V(iT,k)*cos(H(iT,k)) - V(iE,k)*cos(H(iE,k)), V(iT,k)*sin(H(iT,k)) - V(iE,k)*sin(H(iE,k))];
clo = -(dx*dv(1) + dy*dv(2))/max(r,1e-3);
radarSees = r <= 40 && abs(brg) <= 60;
radarWarn = radarSees && r <= 15 && clo >= 0.5;
v2xWarn = false;  vv = dv*dv';
if vv > 1e-3 && r <= 200
    tc = -([dx dy]*dv')/vv;
    v2xWarn = tc > 0 && tc <= 5 && norm([dx dy] + dv*tc) <= 2;
end
end
