function v_safe = cbf_safety_filter(pos, v_nom, R_geo, z_min, alpha)
% CBF_SAFETY_FILTER Minimally invasive CBF projection for cylindrical geofence + altitude floor.
    if nargin < 5, alpha = 2.0; end
    v_safe = v_nom(:);

    % 1. Cylindrical horizontal geofence: h_xy = R_geo^2 - (x^2 + y^2) >= 0
    px = pos(1); py = pos(2);
    h_xy = R_geo^2 - (px^2 + py^2);
    grad_xy = [-2*px; -2*py; 0];
    Lg_xy = dot(grad_xy, v_safe) + alpha * h_xy;
    if Lg_xy < 0
        v_safe = v_safe - (Lg_xy / max(dot(grad_xy, grad_xy), 1e-6)) * grad_xy;
    end

    % 2. Minimum altitude floor: h_z = z - z_min >= 0
    h_z = pos(3) - z_min;
    if v_safe(3) + alpha * h_z < 0
        v_safe(3) = -alpha * h_z;
    end
end
