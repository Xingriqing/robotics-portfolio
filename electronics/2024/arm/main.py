import time
from espmax import ESPMax
from BusServo import BusServo
from machine import UART,Timer
import time
from SuctionNozzle import SuctionNozzle
from machine import Pin
from Buzzer import Buzzer


'------------------------------------------初始化部分-----------------------------------------------------'
key1 = Pin(0, Pin.IN, Pin.PULL_UP)
key2 = Pin(23,Pin.IN,Pin.PULL_UP)
key3 = Pin(22,Pin.IN,Pin.PULL_UP)
led = Pin(2, Pin.OUT)  # 初始化LED
key1_flag =0
key2_flag=0
key3_flag=0
led = Pin(2, Pin.OUT)  # 初始化LED
buzzer = Buzzer()
arm = None  # 初始化为 None，稍后在 main 中进行赋值
my_origin = None  # 起始坐标，稍后在 main 中进行赋值
nozzle = SuctionNozzle()  # 初始化吸嘴
at_ready_position = True  # 全局变量，标志机械臂是否在ready位置
nozzle_on = False  # 标志吸嘴是否打开
uart = None  # 初始化为 None，稍后在 main 中进行赋值
sendbuffer = None  # 初始化为 None，稍后在 main 中进行赋值
last_board = [[0,0,0],[0,0,0],[0,0,0]] #初始化棋盘
k_flag = 1 #初始化ai检测位
finsh_flag =0 #初始化完成下棋标志位
PLAYER_X = 1    #计算机棋
PLAYER_O = 2    #玩家棋
EMPTY = 0       #无
position_check= []#初始化棋子坐标
position_board=[]#初始化棋盘坐标
board_Flag = 0 #棋盘满标志位
check_Flag = 0#棋子满标志位
move_flag=0 #开始移动标志位
Intermediary_flag =0
def initialize_arm():  
    """初始化机械臂"""
    global bus_servo, arm, my_origin  # 使用全局变量
    bus_servo = BusServo()  # 初始化总线舵机
    arm = ESPMax(bus_servo)  # 初始化机械臂
    my_origin = arm.ORIGIN  # 设置起始坐标
    
def initialize_uart():
    """初始化UART"""
    global uart
    uart = UART(1, 9600, tx=32, rx=33)
    uart.init(9600, bits=8, parity=None, stop=1, timeout=0)  # 设置UART为非阻塞模式
    return uart
'---------------------------------------按键部分-------------------------------------------------------'

def key_Identify(tim):
  global key1
  global key1_flag
  global key2
  global key2_flag
  global key3
  global key3_flag
  

  if key1.value() == 0:
    time.sleep_ms(20)
    while key1.value() == 0:
      time.sleep_ms(20)
      key1_flag = 1
  elif key2.value()==0:
    time.sleep_ms(20)
    while key2.value()==0:
      time.sleep_ms(20)
      key2_flag = 1
  elif key3.value()==0:
    time.sleep_ms(20)
    while key3.value() ==0:
      time.sleep_ms(20)
      key3_flag = 1
  else:
    key1_flag =0
    key2_flag=0
    key3_flag=0
    





'----------------------------------------AI算法部分---------------------------------------------------------'

def read_data():
    """读取k210传输来的棋盘状态数据"""
    board_arr=[[0,0,0],[0,0,0],[0,0,0]]
    global finsh_flag
    global uart
    while True:
        readbuffer = uart.readline()
        if readbuffer is not None:
            finsh_flag = 1
            for i in range(3):
                for j in range(3):
                    board_arr[i][j] = int(chr(readbuffer[i * 3 + j]))
            break
    return board_arr



def check_winner(board):  
    """检查行、列和对角线 查看赢家"""
    lines = [
        [board[0][0], board[0][1], board[0][2]],
        [board[1][0], board[1][1], board[1][2]],
        [board[2][0], board[2][1], board[2][2]],
        [board[0][0], board[1][0], board[2][0]],
        [board[0][1], board[1][1], board[2][1]],
        [board[0][2], board[1][2], board[2][2]],
        [board[0][0], board[1][1], board[2][2]],
        [board[2][0], board[1][1], board[0][2]]
    ]
    for line in lines:
        if line == [PLAYER_X, PLAYER_X, PLAYER_X]:
            return PLAYER_X
        if line == [PLAYER_O, PLAYER_O, PLAYER_O]:
            return PLAYER_O
    return None


def is_board_full(board):  
    """查看是否满棋盘"""
    return all(cell != EMPTY for row in board for cell in row)

def minimax(board, is_maximizing):  
    """minimax算法"""
    winner = check_winner(board)
    print(2)
    if winner == PLAYER_X:
        return 1
    if winner == PLAYER_O:
        return -1
    if is_board_full(board):
        return 0

    if is_maximizing:
        best_score = -float('inf')
        for row in range(3):
            for col in range(3):
                if board[row][col] == EMPTY:
                    board[row][col] = PLAYER_X
                    score = minimax(board, False)
                    board[row][col] = EMPTY
                    best_score = max(score, best_score)
        return best_score
    else:
        best_score = float('inf')
        for row in range(3):
            for col in range(3):
                if board[row][col] == EMPTY:
                    board[row][col] = PLAYER_O
                    score = minimax(board, True)
                    board[row][col] = EMPTY
                    best_score = min(score, best_score)
        return best_score

def best_move(board):  
    """使用minimax算法进行计算获取最佳行动位置"""
    best_score = -float('inf')
    move = (-1, -1)
    for row in range(3):
        for col in range(3):
            if board[row][col] == EMPTY:
                board[row][col] = PLAYER_X
                score = minimax(board, False)
                board[row][col] = EMPTY
                if score > best_score:
                    best_score = score
                    move = (row, col)
    return move
    

'----------------------------------计算部分----------------------------------------------'
def modify_tuple(t, index_values):
    """
    对元组的指定位置进行修改
    t: 原始元组
    index_values: 字典，键是下标，值是需要改变的值
    返回修改后的元组
    """
    t_list = list(t)
    for index, operation_value in index_values.items():
        if not (0 <= index < len(t)):
            raise IndexError("Index out of range")
        t_list[index] += operation_value
    return tuple(t_list)
    
def indices_to_num(row, col): #给出对应的行列返回其对应数字
    if row < 0 or row > 2 or col < 0 or col > 2:
        raise ValueError("Row and column must be between 0 and 2")
    
    return row * 3 + col
    
def num_to_indices(num):
    if num < 0 or num > 8:
        raise ValueError("Number must be between 0 and 8")
    
    row = num // 3
    col = num % 3
    return (row, col)
    
'---------------------------------提示音部分-----------------------------------------------'
def make_sound(sound_count):
    for i in range(sound_count):
        buzzer.setBuzzer(80)
        time.sleep(0.3)
      
def start_sound():
    """蜂鸣器提示音"""
    make_sound(3)

'----------------------------------获取点位部分----------------------------------------------'
def get_position():
    """分别获取棋盘的点位和棋子的点位 存储到数组中"""
    global position_board
    global position_check
    global board_Flag
    global check_Flag
    global Intermediary_flag
    global position_Intermediary
    global key1_flag
    while True:
        if key1_flag ==1:
                if board_Flag ==0:
                    position_board.append(arm.read_position())
                    make_sound(1)
                    print(position_board)
                    if len(position_board)==9:
                        board_Flag = 1 
                        time.sleep(1)
                        make_sound(2)
                        
                elif board_Flag ==1 and check_Flag==0:
                    position_check.append(arm.read_position())
                    make_sound(1)
                    print(position_check)
                    if len(position_check)==10:
                        check_Flag=1
                        time.sleep(1)
                        make_sound(2)
                elif board_Flag == 1 and check_Flag ==1 and Intermediary_flag ==0:
                    position_Intermediary = arm.read_position()
                    print(position_Intermediary)
                    Intermediary_flag = 1
                    time.sleep(1)
                    make_sound(2)
                    break
'----------------------------------移动部分-------------------------------------------'
def move_one_step(check_position,board_position):
    global check_Flag
    global board_Flag
    global position_board
    global position_check
    global move_flag
    global position_Intermediary
    arm.set_position(modify_tuple(position_Intermediary,{0:-3,1:2.2,2:-6}),1000) 
    time.sleep_ms(1000) 
        
    arm.set_position(modify_tuple(position_check[check_position],{0:-3,1:2.2,2:30}),1000) 
    time.sleep_ms(1000)
        
    arm.set_position(modify_tuple(position_check[check_position],{0:-3,1:2.2,2:-6}),1000) 
    time.sleep_ms(1000)

    nozzle.on()
    time.sleep_ms(2000)
    arm.set_position(modify_tuple(position_check[check_position],{0:-3,1:2.2,2:30}),1000) 
    time.sleep_ms(1000)
        
        
    arm.set_position(modify_tuple(position_Intermediary,{0:-3,1:2.2,2:-6}),1000) 
    time.sleep_ms(1000) 
        
    arm.set_position(modify_tuple(position_board[board_position],{0:-3,1:2.2,2:0}),1000)
    time.sleep_ms(1000)
    
    nozzle.off()
    time.sleep_ms(1000)
    
    arm.set_position(modify_tuple(position_board[board_position],{0:-3,1:2.2,2:30}),1000)
    time.sleep_ms(1000)
      
    arm.set_position(modify_tuple(position_Intermediary,{0:-3,1:2.2,2:-6}),1000) 
    time.sleep_ms(1000) 
    

'----------------------------------任务部分--------------------------------------------------'
def task1():
    global check_Flag
    global board_Flag
    global position_board
    global position_check
    global move_flag
    global position_Intermediary
    move_finsh_flag=1
    initialize_arm()
    if check_Flag==1 and board_Flag==1 and move_finsh_flag==1 and Intermediary_flag==1:
        move_flag = 1
    if move_flag ==1:
        move_one_step(2,4)
        move_flag=0
        move_finsh_flag=0
        
        
        
def task2():
  make_sound(1)
  time.sleep(5)
  make_sound(1)
  global check_Flag
  global board_Flag
  global position_board
  global position_check
  global move_flag
  global position_Intermediary
  global key2_flag
  move_finsh_flag=1
  initialize_arm()
  position_order=[]
  for i in range(4):
    count =0
    enter_flag = 0
    while enter_flag ==0:
      if key2_flag ==1:
        count+=1
        print(count)
      if key3_flag ==1:
        enter_flag=1
    position_order.append(count)
    make_sound(1)
    print(position_order)
  if check_Flag==1 and board_Flag==1 and move_finsh_flag==1 and Intermediary_flag==1:
    move_flag = 1
  if move_flag ==1:
    move_one_step(2,position_order[0])
    move_one_step(3,position_order[1])
    move_one_step(7,position_order[2])
    move_one_step(8,position_order[3])
    move_flag=0
    move_finsh_flag=0
    
    
    
    
    
def task3():
  make_sound(2)
  time.sleep(5)
  make_sound(1)
  global check_Flag
  global board_Flag
  global position_board
  global position_check
  global move_flag
  global position_Intermediary
  global key2_flag
  get_position()
  move_finsh_flag=1
  initialize_arm()
  position_order=[]
  for i in range(4):
    count =0
    enter_flag = 0
    while enter_flag ==0:
      if key2_flag ==1:
        count+=1
        print(count)
      if key3_flag ==1:
        enter_flag=1
        
    position_order.append(count)
    make_sound(1)
    print(position_order)
  if check_Flag==1 and board_Flag==1 and move_finsh_flag==1 and Intermediary_flag==1:
    move_flag = 1
  if move_flag ==1:
    move_one_step(2,position_order[0])
    move_one_step(3,position_order[1])
    move_one_step(7,position_order[2])
    move_one_step(8,position_order[3])
    move_flag=0
    move_finsh_flag=0
  
  
  
  
def task4():
  make_sound(3)
  time.sleep(5)
  make_sound(1)
  global row
  global col
  global now_board
  global last_board
  global k_flag
  global PLAYER_O
  global PLAYER_X
  global finsh_flag
  global position_check
  global position_board
  PLAYER_O = 1
  PLAYER_X = 2
  count_check=0
  completed_flag = 0
  while completed_flag == 0:
    if key2_flag == 1:
      count_check+=1
    if key3_flag == 1:
      completed_flag = 1
  row,col = num_to_indices(count_check)
  make_sound(1)
  now_board[row][col] = 2
  check_status = [0,1,2,3,4]
  move_one_step(check_status[-1],count_check)
  check_status.pop()
  initialize_uart()
  while 1:
      # 对手回合
      print(read_data())
      make_sound(1)
      led.off()
      print('wait player')
      while(finsh_flag==0):
          time.sleep(0.1)
      
      row,col = 0,0
      now_board = read_data()
      print(now_board)
      for i in range(3):
              for j in range(3):
                  if now_board[i][j]-last_board[i][j]>0:
                      row,col = i,j
                  elif now_board[i][j]-last_board[i][j]<-1:
                      print("down take"+str(i)+","+str(j)+"black check,please put back")
                      k_flag = 0
                      while 1:
                          if read_data()[i][j] == last_board[i][j]:
                              time.sleep(2.0)
                              if read_data()[i][j] == last_board[i][j]:
                                  break
                  elif now_board[i][j]-last_board[i][j]<0:
                      k_flag = 0
                      print("down take"+str(i)+","+str(j)+"white check,please put back")
                      while 1:
                          if read_data()[i][j] == last_board[i][j]:
                              time.sleep(2.0)
                              if read_data()[i][j] == last_board[i][j]:
                                  break
      if k_flag :
          last_board[row][col] = PLAYER_O
          print("palyer completed: "+str(row)+","+str(col))
          if check_winner(last_board):
              print(last_board)
              print("player win")
              make_sound(6)
              break
          if is_board_full(last_board):
              print(last_board)
              print("draw")
              make_sound(5)
              break

      if k_flag :
          # 计算机回合
          row, col = best_move(last_board)
          make_sound(2)
          now_board = read_data()
          print("computer turn:"+str(row)+","+str(col)) #此处导出row 和 col到机械臂
          if check_Flag==1 and board_Flag==1 and  Intermediary_flag==1:
            move_flag = 1
          if move_flag ==1:
            move_one_step(check_status[-1],indices_to_num(row,col))
            check_status.pop()
            led.on()
            
            
          while 1:
              if read_data()[row][col] == PLAYER_X:
                  time.sleep(2.0)
                  if read_data()[row][col] == PLAYER_X:
                      break
          make_sound(2)
         
          print("computer completed:")
          last_board[row][col] = PLAYER_X
          

          if check_winner(last_board):
              print(last_board)
              print("computer win")
              make_sound(4)
              break
          if is_board_full(last_board):
              print(last_board)
              print("draw!")
              make_sound(5)
              break
      else:
          k_flag = 1
      finsh_flag=0

def task5():
  make_sound(4)
  global row
  global col
  global now_board
  global last_board
  global k_flag
  global PLAYER_O
  global PLAYER_X
  global finsh_flag
  global position_check
  global position_board
  
  initialize_uart()
  check_status=[0,1,2,3,4]
  while 1:
      # 对手回合
      
      
      print(read_data())
      make_sound(1)
      led.off()
      print('wait player')
      while(finsh_flag==0):
          time.sleep(0.1)
      
      row,col = 0,0
      now_board = read_data()
      print(now_board)
      for i in range(3):
              for j in range(3):
                  if now_board[i][j]-last_board[i][j]>0:
                      row,col = i,j
                  elif now_board[i][j]-last_board[i][j]<-1:
                      print("down take"+str(i)+","+str(j)+"black check,please put back")
                      k_flag = 0
                      while 1:
                          if read_data()[i][j] == last_board[i][j]:
                              time.sleep(2.0)
                              if read_data()[i][j] == last_board[i][j]:
                                  break
                  elif now_board[i][j]-last_board[i][j]<0:
                      k_flag = 0
                      print("down take"+str(i)+","+str(j)+"white check,please put back")
                      while 1:
                          if read_data()[i][j] == last_board[i][j]:
                              time.sleep(2.0)
                              if read_data()[i][j] == last_board[i][j]:
                                  break
      if k_flag :
          last_board[row][col] = PLAYER_O
          print("palyer completed: "+str(row)+","+str(col))
          if check_winner(last_board):
              print(last_board)
              print("player win")
              make_sound(6)
              break
          if is_board_full(last_board):
              print(last_board)
              print("draw")
              make_sound(5)
              break

      if k_flag :
          # 计算机回合
          row, col = best_move(last_board)
          make_sound(2)
          now_board = read_data()
          print("computer turn:"+str(row)+","+str(col)) #此处导出row 和 col到机械臂
          if check_Flag==1 and board_Flag==1 and  Intermediary_flag==1:
            move_flag = 1
          if move_flag ==1:
            move_one_step(check_status[-1],indices_to_num(row,col))
            check_status.pop()
            led.on()
            
            
          while 1:
              if read_data()[row][col] == PLAYER_X:
                  time.sleep(2.0)
                  if read_data()[row][col] == PLAYER_X:
                      break
          make_sound(2)
          
          print("computer completed:")
          last_board[row][col] = PLAYER_X
          

          if check_winner(last_board):
              print(last_board)
              print("computer win")
              make_sound(4)
              break
          if is_board_full(last_board):
              print(last_board)
              print("draw!")
              make_sound(5)
              break
      else:
          k_flag = 1
      finsh_flag=0
  
  
  def task6():
    make_sound(6)
    sleep(1)
'-----------------------------------主程序区域-------------------------------------------------------'
tim = Timer(2)
tim.init(period=40, mode=Timer.PERIODIC,callback=key_Identify)
initialize_arm()

    
    
get_position()
count_task=0
while True:

  run_task=0
  make_sound(count_task)
  time.sleep(2)
  if key2_flag ==1:
    count_task+=1
    run_task = 1
    print(1)
  if count_task==1 and run_task==1:
    task1()
    run_task =0
  elif count_task==2 and run_task == 1:
    task2()
    run_task =0
    
  elif count_task ==3 and run_task==1:
    task6()
    run_task =0
  elif count_task==4 and run_task == 1:
    task5()
    run_task =0
  elif count_task==5 and run_task == 1:
    task4()
    run_task =0
  elif count_task==6 and run_task == 1:
    task3()
    run_task =0
  if count_task>6:
    count_task =1




  












