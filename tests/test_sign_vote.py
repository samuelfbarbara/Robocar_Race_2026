import pytest
from trekking_mission.sign_vote import SignVote
from trekking_perception.signs.detector import Route, SignObservation

DEPTH_RANGE_M = (0.3, 3.0)


def observation(route, score=0.9):
    return SignObservation(route, score, "accepted" if route else "no_detection")


@pytest.fixture
def vote():
    return SignVote(min_confidence=0.6, confirm_count=3, window_s=1.0, depth_range_m=DEPTH_RANGE_M)


def test_one_vote_short_of_the_count_does_not_confirm_and_the_nth_does(vote):
    assert vote.add(observation(Route.LEFT), 1.5, 0.0) is None
    assert vote.add(observation(Route.LEFT), 1.5, 0.1) is None
    assert vote.add(observation(Route.LEFT), 1.5, 0.2) is Route.LEFT
    assert vote.votes == ((0.0, Route.LEFT), (0.1, Route.LEFT), (0.2, Route.LEFT))


def test_low_score_and_missing_route_do_not_vote(vote):
    for index in range(5):
        assert vote.add(observation(Route.LEFT, score=0.59), 1.5, index * 0.1) is None
        assert vote.add(observation(None, score=0.0), 1.5, index * 0.1) is None
    assert vote.votes == ()


@pytest.mark.parametrize("depth_m", [0.29, 3.01])
def test_depth_outside_the_range_does_not_vote(vote, depth_m):
    for index in range(5):
        assert vote.add(observation(Route.LEFT), depth_m, index * 0.1) is None
    assert vote.votes == ()


def test_missing_depth_votes_normally(vote):
    results = [vote.add(observation(Route.RIGHT), None, index * 0.1) for index in range(3)]
    assert results == [None, None, Route.RIGHT]


def test_old_votes_expire_with_the_time_window(vote):
    vote.add(observation(Route.LEFT), 1.5, 0.0)
    vote.add(observation(Route.LEFT), 1.5, 0.1)
    assert vote.add(observation(Route.LEFT), 1.5, 1.5) is None
    assert vote.votes == ((1.5, Route.LEFT),)


def test_split_votes_do_not_confirm_until_one_route_has_the_count_and_a_strict_majority(vote):
    sequence = [Route.LEFT, Route.RIGHT, Route.LEFT, Route.RIGHT]
    assert [vote.add(observation(route), 1.5, index * 0.1) for index, route in enumerate(sequence)] == [None] * 4
    assert vote.add(observation(Route.RIGHT), 1.5, 0.4) is Route.RIGHT


def test_confirmation_is_not_repeated_until_reset(vote):
    for index in range(3):
        vote.add(observation(Route.LEFT), 1.5, index * 0.1)
    assert vote.add(observation(Route.LEFT), 1.5, 0.3) is None
    assert vote.add(observation(Route.RIGHT), 1.5, 0.4) is None
    vote.reset()
    assert vote.votes == ()
    results = [vote.add(observation(Route.RIGHT), 1.5, 0.5 + index * 0.1) for index in range(3)]
    assert results == [None, None, Route.RIGHT]


def test_best_score_is_the_highest_among_the_confirmed_route_votes(vote):
    vote.add(observation(Route.LEFT, 0.7), 1.5, 0.0)
    vote.add(observation(Route.LEFT, 0.95), 1.5, 0.1)
    vote.add(observation(Route.LEFT, 0.8), 1.5, 0.2)
    assert vote.best_score == 0.95
