function [x, P] = mu_normalizeQ(x, P)
% MU_NORMALIZEQ  Normalize the quaternion

  if norm(x(1:4)) == 0
    x(1:4) = [1; 0; 0; 0];
    return;
  end

  x(1:4)  = x(1:4) / norm(x(1:4));
  if x(1) < 0
    x(1:4) = -x(1:4);
  end
end
