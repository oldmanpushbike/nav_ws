"""Shared PCD filters used by the original importer GUI and local web workbench.

Keep original importer defaults; no implicit coordinate transforms.
"""
def statistical_filter(cloud):
    return cloud.remove_statistical_outlier(nb_neighbors=20, std_ratio=1.5)


def radius_filter(cloud, downsample_m):
    return cloud.remove_radius_outlier(nb_points=12, radius=max(float(downsample_m) * 2.0, 0.20))
