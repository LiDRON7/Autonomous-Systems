from navigation.grid import RollingGrid


def test_inflates_and_expires_observations():
    grid = RollingGrid(resolution=1.0, size_m=10.0, inflation_m=1.0, expiry_s=2.0)
    origin = (0.0, 0.0)
    grid.observe([(5.2, 5.2)], origin, now_s=1.0)
    assert (5, 5) in grid.occupied
    assert (4, 5) in grid.occupied
    grid.expire(now_s=3.1)
    assert not grid.occupied


def test_reprojects_observations_when_grid_recenters():
    grid = RollingGrid(resolution=1.0, size_m=10.0, inflation_m=0.1, expiry_s=5.0)
    grid.observe([(5.0, 5.0)], (0.0, 0.0), now_s=1.0)
    assert (5, 5) in grid.occupied
    grid.observe([], (2.0, 2.0), now_s=2.0)
    assert (3, 3) in grid.occupied
    assert (5, 5) not in grid.occupied


def test_world_cell_round_trip_stays_within_resolution():
    grid = RollingGrid(resolution=0.5)
    origin = (-4.0, -4.0)
    point = (1.2, -0.7)
    restored = grid.to_world(grid.to_cell(point, origin), origin)
    assert abs(restored[0] - point[0]) <= grid.resolution / 2
    assert abs(restored[1] - point[1]) <= grid.resolution / 2


def test_observation_is_projected_without_world_rounding():
    grid = RollingGrid(resolution=1.0, size_m=10.0, inflation_m=0.0)
    grid.observe([(0.8, 0.8)], (0.0, 0.0), now_s=1.0)
    assert set(grid.occupied) == {(0, 0)}
    grid.observe([], (0.9, 0.9), now_s=1.5)
    assert not grid.occupied


def test_recentering_also_expires_old_obstacles():
    grid = RollingGrid(resolution=1.0, inflation_m=0.0, expiry_s=2.0)
    grid.observe([(5.2, 5.2)], (0.0, 0.0), now_s=1.0)
    grid.observe([], (1.0, 1.0), now_s=4.0)
    assert not grid.occupied


def test_observation_storage_is_bounded():
    grid = RollingGrid(
        resolution=1.0,
        size_m=20.0,
        inflation_m=0.0,
        expiry_s=10.0,
        max_observations=100,
    )
    origin = (0.0, 0.0)

    points = [
        (float(i) / 1000.0, 5.0)
        for i in range(1000)
    ]
    grid.observe(points, origin, now_s=1.0)
    assert len(grid.observations) <= 100
    grid.observe([(10.0, 10.0)], origin, now_s=2.0)
    assert len(grid.observations) <= 100
    assert (10.0, 10.0) in grid.observations
    grid.observe([], origin, now_s=20.0)
    assert len(grid.observations) == 0
    assert not grid.occupied


def test_cap_keeps_obstacle_late_in_a_large_frame():
    grid = RollingGrid(resolution=0.5, size_m=30.0, inflation_m=0.0)
    wall = [(1.0 + i * 1e-3, 1.0) for i in range(6000)]
    grid.observe(wall + [(10.0, 10.0)], (0.0, 0.0), now_s=1.0)
    assert grid.to_cell((10.0, 10.0), (0.0, 0.0)) in grid.occupied
    assert len(grid.observations) <= grid.max_observations


def test_obstacle_just_off_the_map_still_inflates_into_it():
    grid = RollingGrid(resolution=1.0, size_m=10.0, inflation_m=2.0)
    grid.observe([(-1.5, 5.5)], (0.0, 0.0), now_s=1.0)  # cell (-2, 5), outside the map
    assert (0, 5) in grid.occupied and (1, 5) not in grid.occupied
    assert all(grid.in_bounds(cell) for cell in grid.occupied)


def test_origin_is_on_whole_cells_so_cells_do_not_shift_between_ticks():
    grid = RollingGrid(resolution=0.4, size_m=25.0)
    for center in ((0.13, -7.77), (0.21, -7.74), (100.05, 3.3)):
        origin = grid.origin_around(center)
        assert all(abs(o / 0.4 - round(o / 0.4)) < 1e-9 for o in origin)
        # The drone stays within a cell of the middle of the map.
        assert all(abs(c - (o + grid.width * 0.4 / 2)) <= 0.4 for c, o in zip(center, origin))
    # The window moves in whole cells, so an obstacle keeps the same cell in the world as the drone moves.
    point = (5.07, 1.13)
    centres = {grid.to_world(grid.to_cell(point, grid.origin_around((0.13 + 0.05 * i, -7.77))),
                             grid.origin_around((0.13 + 0.05 * i, -7.77))) for i in range(20)}
    assert len({(round(x, 6), round(y, 6)) for x, y in centres}) == 1


def test_frame_keeps_one_measured_point_per_cell():
    grid = RollingGrid(resolution=1.0, size_m=10.0, inflation_m=0.0)
    grid.observe([(5.2, 5.2), (5.9, 5.1), (6.1, 5.1), (float("nan"), 1.0)], (0.0, 0.0), now_s=1.0)
    assert len(grid.observations) == 2 and (6.1, 5.1) in grid.observations
    assert set(grid.occupied) == {(5, 5), (6, 5)}


def test_single_stray_point_is_not_an_obstacle():
    grid = RollingGrid(resolution=0.4, inflation_m=0.0, min_points=3)
    origin = grid.origin_around((0.0, 0.0))
    grid.observe([(2.0, 2.0)], origin, 0.0)
    assert not grid.occupied
    grid.observe([(5.0, 5.0), (5.1, 5.05), (5.05, 5.1)], origin, 0.1)
    assert grid.to_cell((5.0, 5.0), origin) in grid.occupied
