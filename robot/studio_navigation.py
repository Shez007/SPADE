"""Room-frame telemetry and reachable, obstacle-inflated frontier goals."""
import collections
import math


def yaw(q):
    return math.atan2(2 * (q.w * q.z + q.x * q.y), 1 - 2 * (q.y * q.y + q.z * q.z))


def frontier_goals(grid, pose, clearance=.28):
    width, height, res = grid.info.width, grid.info.height, grid.info.resolution
    if not (0 < width * height <= 1500000 and res > 0 and len(grid.data) == width * height):
        return []
    if not pose or pose["frame"] != grid.header.frame_id:
        return []
    origin = grid.info.origin
    angle = yaw(origin.orientation)
    c, s = math.cos(angle), math.sin(angle)
    dx, dy = pose["x"] - origin.position.x, pose["y"] - origin.position.y
    cx, cy = math.floor((c*dx+s*dy)/res), math.floor((-s*dx+c*dy)/res)
    if not (0 <= cx < width and 0 <= cy < height):
        return []
    def neighbors(i):
        x, y = i % width, i // width
        if x: yield i-1
        if x+1 < width: yield i+1
        if y: yield i-width
        if y+1 < height: yield i+width
    # Work in a bounded local window to leave time for the hardware watchdog.
    radius = min(100, max(8, int(5/res)))
    cells = [row*width+col for row in range(max(0,cy-radius),min(height,cy+radius+1))
             for col in range(max(0,cx-radius),min(width,cx+radius+1))]
    region = set(cells)
    free = {i for i in cells if 0 <= grid.data[i] <= 20}
    hazards = {i for i in cells if grid.data[i] > 20}
    for _ in range(min(radius, math.ceil(clearance*1.42/res))):
        free.difference_update(hazards)
        hazards = {n for i in hazards for n in neighbors(i) if n in free}
    free.difference_update(hazards)
    start = cy*width+cx
    if start not in free: return []
    queue = collections.deque([start])
    distances = {start: 0}
    frontier = set()
    while queue:
        i = queue.popleft()
        for n in neighbors(i):
            if n in region and grid.data[n] == -1: frontier.add(i)
            if n in free and n not in distances:
                distances[n] = distances[i]+1
                queue.append(n)
    goals = []
    while frontier:
        seed = frontier.pop()
        group, todo = [seed], [seed]
        while todo:
            for n in neighbors(todo.pop()):
                if n in frontier:
                    frontier.remove(n); group.append(n); todo.append(n)
        if len(group) < 4: continue
        mx = sum(i%width for i in group)/len(group)
        my = sum(i//width for i in group)/len(group)
        i = min(group,key=lambda j:(j%width-mx)**2+(j//width-my)**2)
        x, y = (i%width+.5)*res, (i//width+.5)*res
        wx, wy = origin.position.x+c*x-s*y, origin.position.y+s*x+c*y
        if math.hypot(wx-pose["x"],wy-pose["y"]) < .45: continue
        goals.append((len(group)/(1+distances[i]*res),dict(x=wx,y=wy,theta=math.atan2(wy-pose["y"],wx-pose["x"]),frame=pose["frame"],kind="frontier")))
    return [p for _,p in sorted(goals,key=lambda row:-row[0])[:16]]
