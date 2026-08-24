from gps_lidar_sync.matcher import GpsSample, LidarFrame, MatchStatus, Matcher
from gps_lidar_sync.queue_manager import BoundedQueue, EvictReason


def test_causal_match_rejects_future_gps():
    queue = BoundedQueue(10, 5.0)
    queue.push(GpsSample(10.1, None), 10.1)
    result = Matcher(max_residual_sec=0.2).match(LidarFrame(10.0, None), queue)
    assert result.status == MatchStatus.NO_GPS


def test_reuses_gps_within_window():
    queue = BoundedQueue(10, 5.0)
    gps = GpsSample(10.0, None)
    queue.push(gps, 10.0)
    matcher = Matcher(max_residual_sec=0.3, max_gps_age_sec=1.0)
    assert matcher.match(LidarFrame(10.1, None), queue).status == MatchStatus.ACCEPTED
    second = matcher.match(LidarFrame(10.2, None), queue)
    assert second.reused is True


def test_measured_gps_age_window_accepts_reuse_then_rejects_stale_fix():
    queue = BoundedQueue(20, 5.0)
    queue.push(GpsSample(10.0, None), 10.0)
    matcher = Matcher(max_residual_sec=3.5, max_gps_age_sec=3.5)
    first = matcher.match(LidarFrame(10.4, None), queue)
    reused = matcher.match(LidarFrame(12.3, None), queue)
    stale = matcher.match(LidarFrame(13.6, None), queue)
    assert first.status == MatchStatus.ACCEPTED
    assert first.reused is False
    assert reused.status == MatchStatus.ACCEPTED
    assert reused.reused is True
    assert stale.status == MatchStatus.REJECTED_AGE


def test_oldest_queue_item_is_evicted():
    queue = BoundedQueue(2, 5.0)
    queue.push(GpsSample(1.0, None), 1.0)
    queue.push(GpsSample(2.0, None), 2.0)
    queue.push(GpsSample(3.0, None), 3.0)
    assert len(queue) == 2
    eviction = queue.drain_evictions()[0]
    assert eviction.stamp_sec == 1.0
    assert eviction.reason == EvictReason.OVERFLOW


def test_distinguishes_age_from_residual_rejection():
    queue = BoundedQueue(10, 5.0)
    queue.push(GpsSample(10.0, None), 10.0)
    residual = Matcher(max_residual_sec=0.1, max_gps_age_sec=1.0).match(
        LidarFrame(10.2, None), queue)
    stale = Matcher(max_residual_sec=0.1, max_gps_age_sec=1.0).match(
        LidarFrame(11.1, None), queue)
    assert residual.status == MatchStatus.REJECTED_RESIDUAL
    assert stale.status == MatchStatus.REJECTED_AGE


def test_queue_orders_out_of_order_samples():
    queue = BoundedQueue(3, 10.0)
    queue.push(GpsSample(3.0, None), 3.0)
    queue.push(GpsSample(1.0, None), 3.0)
    queue.push(GpsSample(2.0, None), 3.0)
    assert [sample.stamp_sec for sample in queue] == [1.0, 2.0, 3.0]


def test_duplicate_does_not_consume_queue_memory():
    queue = BoundedQueue(3, 10.0)
    assert queue.push(GpsSample(1.0, None, size_bytes=200), 1.0)
    assert not queue.push(GpsSample(1.0, None, size_bytes=200), 1.0)
    assert len(queue) == 1
    assert queue.size_bytes == 200
    assert queue.drain_evictions()[0].reason == EvictReason.DUPLICATE


def test_stale_eviction_does_not_retain_message():
    queue = BoundedQueue(3, 1.0)
    queue.push(GpsSample(1.0, object(), size_bytes=200), 1.0)
    queue.evict_stale(2.1)
    eviction = queue.drain_evictions()[0]
    assert not hasattr(eviction, "item")
    assert queue.size_bytes == 0
