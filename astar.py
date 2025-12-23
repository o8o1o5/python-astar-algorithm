import pygame;
import random;
import heapq;

WIDTH = 600;
ROWS = 60;
WIN = pygame.display.set_mode((WIDTH, WIDTH));
pygame.display.set_caption("A* 알고리즘 최단 경로 탐색기");

WHITE = (255, 255, 255);    # 빈 공간
BLACK = (0, 0, 0);          # 벽
ORANGE = (255, 165, 0);     # 시작점
TURQUOISE = (64, 224, 208); # 도착점
RED = (255, 0, 0);          # 탐색 완료
GREEN = (0, 255, 0);        # 탐색 중
PURPLE = (128, 0, 128);     # 최단 경로
GREY = (128, 128, 128);     # 격자 선

# 각 격자 칸의 상태를 관리합니다.
class Spot:
  def __init__(self, row, col, width, total_rows):
    self.row = row;
    self.col = col;
    self.x = row * width;
    self.y = col * width;
    self.color = WHITE;
    self.neighbors = [];
    self.width = width;
    self.total_rows = total_rows;

  def get_pos(self): return self.row, self.col;
  def is_barrier(self): return self.color == BLACK;
  def reset(self): self.color = WHITE;
  def make_start(self): self.color = ORANGE;
  def make_barrier(self): self.color = BLACK;
  def make_end(self): self.color = TURQUOISE;
  def make_closed(self): self.color = RED;
  def make_open(self): self.color = GREEN;
  def make_path(self): self.color = PURPLE;

  def draw(self, win):
    pygame.draw.rect(win, self.color, (self.x, self.y, self.width, self.width));

  def update_neighbors(self, grid):
    self.neighbors = [];
    # 벽이 아닌 경우에 이웃으로 간주하여 어펜드합니다.
    if self.row < self.total_rows - 1 and not grid[self.row + 1][self.col].is_barrier():
      self.neighbors.append(grid[self.row + 1][self.col]);
    if self.row > 0 and not grid[self.row - 1][self.col].is_barrier():
      self.neighbors.append(grid[self.row - 1][self.col]);
    if self.col < self.total_rows - 1 and not grid[self.row][self.col + 1].is_barrier():
      self.neighbors.append(grid[self.row][self.col + 1]);
    if self.col > 0 and not grid[self.row][self.col - 1].is_barrier():
      self.neighbors.append(grid[self.row][self.col - 1]);

# 휴리스틱 (맨하탄 거리)
def h(p1, p2):
  x1, y1 = p1;
  x2, y2 = p2;
  return abs(x1 - x2) + abs(y1 - y2);

# 최단 경로 복원 :
# 다익스트라, 플로이드-워셜 등의 경로 탐색 함수가 실행되어 거리 비용을 갱신할 때,
# 현재 노드에 최단 경로로 도달하게 해준 직전 노드의 식별자를 배열이나 맵에 저장한 뒤
# 기록된 노드 정보를 거꾸로 뒤집어 출발지에서 목적지까지의 최단 경로를 얻습니다.
def reconstruct_path(came_from, current, draw):
  # 현재 칸이 기록되어 있다면
  while current in came_from:
    current = came_from[current];
    # 현재 칸을 보라색으로 색칠한다
    current.make_path();
    draw();

# Astar 알고리즘
def algorithm(draw, grid, start, end):
  count = 0;
  open_set = []; # 우선순위 큐
  heapq.heappush(open_set, (0, count, start));
  came_from = {};
  # g_score: 시작점에서 현재 칸까지 오는데 드는 실제 비용입니다.
  g_score = {spot: float("inf") for row in grid for spot in row};
  g_score[start] = 0;
  # f_score: g 점수에 목적지까지 남은 맨하탄 거리를 더한 총점입니다.
  f_score = {spot: float("inf") for row in grid for spot in row};
  f_score[start] = h(start.get_pos(), end.get_pos());

  open_set_hash = {start}; # 집합

  # open_set:      heapq로, f 점수가 가장 낮은 노드를 항상 맨 위로 올립니다.
  #                따라서 매번 모든 노드를 검사하지 않고도 가장 유망한 후보를
  #                O(logN) 시간만에 꺼낼 수 있습니다.

  # open_set_hash: set로, heapq 내부의 특정 요소가 있는지 확인하는 것은
  #                느리기 때문에, 같은 데이터를 집합에 담아 O(1) 시간만에
  #                확인할 수 있도록 이중으로 관리합니다.

  while open_set:
    for event in pygame.event.get():
      if event.type == pygame.QUIT: pygame.quit();

    current = heapq.heappop(open_set)[2]; # f 점수가 가장 낮은 노드에 대하여,
    open_set_hash.remove(current);

    if current == end: # 만약 꺼낸 노드가 도착점이라면 최단 경로 복원을 호출한다.
      reconstruct_path(came_from, end, draw);
      end.make_end();
      return True;

    for neighbor in current.neighbors:
      # 현재 칸을 거쳐 이웃 칸으로 갈 때 + 1 (한 칸 이동이므로)
      temp_g_score = g_score[current] + 1;

      # 만일 지금 찾은 길이 이전에 알던 길보다 더 빠르다면,
      if temp_g_score < g_score[neighbor]:
        # 정보 최적화 (업데이트)
        came_from[neighbor] = current;
        g_score[neighbor] = temp_g_score;
        # f(x) = g(x) + h(x)
        f_score[neighbor] = temp_g_score + h(neighbor.get_pos(), end.get_pos());
        if neighbor not in open_set_hash:
          count += 1;
          heapq.heappush(open_set, (f_score[neighbor], count, neighbor));
          open_set_hash.add(neighbor);
          # 후보군에 추가됨 (초록색)
          neighbor.make_open();

    draw();
    # 탐색이 완료됨 (빨간색)
    if current != start: current.make_closed();
  return False;

def make_grid(rows, width):
  grid = [];
  gap = width // rows;
  for i in range(rows):
    grid.append([]);
    for j in range(rows):
      grid[i].append(Spot(i, j, gap, rows))
  return grid;

# 시각화 담당 코드입니다 (별로 안 중요함)
def draw(win, grid, rows, width):
  # 격자를 그립니다
  win.fill(WHITE);
  for row in grid:
    for spot in row: spot.draw(win);
  gap = width // rows;
  for i in range(rows):
    pygame.draw.line(win, GREY, (0, i*gap), (width, i*gap));
    pygame.draw.line(win, GREY, (i*gap, 0), (i*gap, width));
  pygame.display.update();

def get_clicked_pos(pos, rows, width):
  gap = width // rows;
  y, x = pos;
  return y // gap, x // gap;

# 메인 루프 코드입니다
def main(win, width):
  grid = make_grid(ROWS, width);
  start = None;
  end = None;
  run = True;

  while run:
    draw(win, grid, ROWS, width);
    for event in pygame.event.get():
      if event.type == pygame.QUIT: run = False;

      if pygame.mouse.get_pressed()[0]: # 좌 클릭
        pos = pygame.mouse.get_pos();
        row, col = get_clicked_pos(pos, ROWS, width);
        spot = grid[row][col];
        if not start and spot != end:
          start = spot;
          start.make_start()
        elif not end and spot != start:
          end = spot;
          end.make_end();
        elif spot != end and spot != start:
          spot.make_barrier();

      elif pygame.mouse.get_pressed()[2]: # 우 클릭
        pos = pygame.mouse.get_pos();
        row, col = get_clicked_pos(pos, ROWS, width);
        grid[row][col].reset();
        if grid[row][col] == start: start = None;
        elif grid[row][col] == end: end = None;

      if event.type == pygame.KEYDOWN:
        if event.key == pygame.K_SPACE and start and end:
          for row in grid:
            for spot in row: spot.update_neighbors(grid);
          algorithm(lambda: draw(win, grid, ROWS, width), grid, start, end);

        if event.key == pygame.K_r:
          start = None;
          end = None;
          grid = make_grid(ROWS, width);
          for row in grid:
            for spot in row:
              if random.random() < 0.3: spot.make_barrier();
  
  pygame.quit()

main(WIN, WIDTH);