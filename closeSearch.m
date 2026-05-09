function [obst_idx, obst_dist] = closeSearch(obst_points, x, y)

[obst_idx, obst_dist] = dsearchn(obst_points, [x y]);

end