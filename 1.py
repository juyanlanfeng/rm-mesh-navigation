import pygame
import random
import sys

# 初始化 Pygame
pygame.init()

# 屏幕大小
SCREEN_WIDTH = 800
SCREEN_HEIGHT = 600
screen = pygame.display.set_mode((SCREEN_WIDTH, SCREEN_HEIGHT))
pygame.display.set_caption("飞机大战 - 用代码绘制图形")

# 颜色定义
WHITE = (255, 255, 255)
BLACK = (0, 0, 0)
RED = (255, 0, 0)
BLUE = (0, 0, 255)
YELLOW = (255, 255, 0)

# 玩家飞机
player_width = 50
player_height = 40
player_x = SCREEN_WIDTH // 2 - player_width // 2
player_y = SCREEN_HEIGHT - player_height - 10
player_speed = 5

# 敌机
enemy_width = 50
enemy_height = 40
enemy_x = random.randint(0, SCREEN_WIDTH - enemy_width)
enemy_y = random.randint(-100, -40)
enemy_speed = 3

# 子弹
bullet_width = 5
bullet_height = 15
bullet_x = 0
bullet_y = player_y
bullet_speed = 7
bullet_state = "ready"  # "ready" 表示子弹未发射，"fire" 表示子弹正在发射

# 分数
score = 0
font = pygame.font.Font(None, 36)

def draw_player(x, y):
    """绘制玩家飞机"""
    pygame.draw.polygon(screen, BLUE, [(x, y), (x + player_width, y), (x + player_width // 2, y - player_height)])
    pygame.draw.rect(screen, YELLOW, (x + player_width // 4, y - player_height // 2, player_width // 2, player_height // 2))

def draw_enemy(x, y):
    """绘制敌机"""
    pygame.draw.rect(screen, RED, (x, y, enemy_width, enemy_height))

def fire_bullet(x, y):
    """绘制子弹"""
    global bullet_state
    bullet_state = "fire"
    pygame.draw.rect(screen, WHITE, (x, y, bullet_width, bullet_height))

def is_collision(enemy_x, enemy_y, bullet_x, bullet_y):
    """检测碰撞"""
    if (enemy_x < bullet_x < enemy_x + enemy_width) and (enemy_y < bullet_y < enemy_y + enemy_height):
        return True
    return False

# 游戏主循环
running = True
clock = pygame.time.Clock()

while running:
    screen.fill(BLACK)  # 设置背景颜色

    # 事件处理
    for event in pygame.event.get():
        if event.type == pygame.QUIT:
            running = False

    # 检测按键
    keys = pygame.key.get_pressed()
    if keys[pygame.K_LEFT]:
        player_x -= player_speed
    if keys[pygame.K_RIGHT]:
        player_x += player_speed
    if keys[pygame.K_SPACE] and bullet_state == "ready":
        bullet_x = player_x + player_width // 2 - bullet_width // 2
        fire_bullet(bullet_x, bullet_y)

    # 限制玩家飞机在屏幕范围内
    player_x = max(0, min(SCREEN_WIDTH - player_width, player_x))

    # 更新敌机位置
    enemy_y += enemy_speed
    if enemy_y > SCREEN_HEIGHT:
        enemy_y = random.randint(-100, -40)
        enemy_x = random.randint(0, SCREEN_WIDTH - enemy_width)

    # 更新子弹位置
    if bullet_state == "fire":
        fire_bullet(bullet_x, bullet_y)
        bullet_y -= bullet_speed
    if bullet_y < 0:
        bullet_y = player_y
        bullet_state = "ready"

    # 碰撞检测
    if is_collision(enemy_x, enemy_y, bullet_x, bullet_y):
        bullet_y = player_y
        bullet_state = "ready"
        score += 1
        enemy_x = random.randint(0, SCREEN_WIDTH - enemy_width)
        enemy_y = random.randint(-100, -40)

    # 绘制玩家飞机和敌机
    draw_player(player_x, player_y)
    draw_enemy(enemy_x, enemy_y)

    # 显示分数
    score_text = font.render(f"Score: {score}", True, WHITE)
    screen.blit(score_text, (10, 10))

    # 更新屏幕
    pygame.display.update()
    clock.tick(60)

# 退出游戏
pygame.quit()
sys.exit()