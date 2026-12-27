"""`sort_keys`: an ascending sort of packed pair keys that allocates nothing (ROADMAP 17.79, #308)."""


def sort_keys(mut keys: List[Int], tmp: Span[Int, MutUnsafeUntrackedOrigin]):
    """Ascending sort by merging the runs already present, two at a time, through `tmp` (at least `len(keys)` long).
    A step's contact keys come out of the pair loop nearly sorted, so one or two passes do; the standard `sort`
    allocates (ROADMAP 17.79)."""
    var n = len(keys)
    while True:
        var i = 0
        var merges = 0
        while i < n:
            var mid = i + 1
            while mid < n and keys[mid - 1] <= keys[mid]:
                mid += 1
            if mid == n:
                break
            var end = mid + 1
            while end < n and keys[end - 1] <= keys[end]:
                end += 1
            # the first run moves to `tmp`; the write position never passes the second run's read position
            for k in range(i, mid):
                tmp[k - i] = keys[k]
            var x = 0
            var nx = mid - i
            var y = mid
            var w = i
            while x < nx:
                if y < end and keys[y] < tmp[x]:
                    keys[w] = keys[y]
                    y += 1
                else:
                    keys[w] = tmp[x]
                    x += 1
                w += 1
            merges += 1
            i = end
        if merges == 0:
            return
