import time, os, sys
from media.sensor import *
from media.display import *
from media.media import *
from ybUtils.YbKey import YbKey
# 显示参数 / Display parameters
DISPLAY_WIDTH = 640   # LCD显示宽度 / LCD display width
DISPLAY_HEIGHT = 480  # LCD显示高度 / LCD display height
key = YbKey()
# 定义照片保存的文件夹路径
# 我们将白色和黑色的柱子分开存放，便于后续标注
SAVE_PATH_WHITE = "/data/dataset/white_pillar2"
SAVE_PATH_BLACK = "/data/dataset/black_pillar2"



def init_sensor():
    """初始化摄像头 / Initialize camera sensor"""
    sensor = Sensor()
    sensor.reset()
    sensor.set_framesize(width=1280, height=720)
    sensor.set_pixformat(Sensor.RGB565)
    return sensor

def init_display():
    """初始化显示 / Initialize display"""
    Display.init(Display.ST7701, to_ide=True)
    MediaManager.init()

# 2. 检查并创建文件夹
# 这个函数用来确保保存照片的文件夹存在
def ensure_dir(directory):
    """
    递归创建目录
    (Recursively create directory)
    """
    # 如果目录为空字符串或根目录，直接返回
    # (If directory is empty string or root directory, return directly)
    if not directory or directory == '/':
        return

    # 处理路径分隔符，确保使用标准格式
    # (Process path separators to ensure standard format)
    directory = directory.rstrip('/')

    try:
        # 尝试获取目录状态，如果目录存在就直接返回
        # (Try to get directory status, if directory exists then return directly)
        os.stat(directory)
        print(f'目录已存在: {directory}')
        # (Directory already exists: {directory})
        return
    except OSError:
        # 目录不存在，需要创建
        # (Directory does not exist, need to create)

        # 分割路径以获取父目录
        # (Split path to get parent directory)
        if '/' in directory:
            parent = directory[:directory.rindex('/')]
            if parent and parent != directory:  # 避免无限递归
                                                # (Avoid infinite recursion)
                ensure_dir(parent)

        try:
            # 创建目录
            # (Create directory)
            os.mkdir(directory)
            print(f'已创建目录: {directory}')
            # (Directory created: {directory})
        except OSError as e:
            # 可能是并发创建导致的冲突，再次检查目录是否存在
            # (Possible conflict due to concurrent creation, check again if directory exists)
            try:
                os.stat(directory)
                print(f'目录已被其他进程创建: {directory}')
                # (Directory has been created by another process: {directory})
            except:
                # 如果仍然不存在，则确实出错了
                # (If it still doesn't exist, there is definitely an error)
                print(f'创建目录时出错: {e}')
                # (Error creating directory: {e})
    except Exception as e:
        # 捕获其他可能的异常
        # (Catch other possible exceptions)
        print(f'处理目录时出错: {e}')
        # (Error processing directory: {e})
def delete_directory(path):
    """
    递归删除目录及其所有内容
    (Recursively delete a directory and all its contents)
    """
    try:
        # 检查路径是否存在 / Check if the path exists
        os.stat(path)
    except OSError:
        print(f"目录不存在，无需删除: {path}")
        # (Directory does not exist, no need to delete: {path})
        return

    print(f"正在删除目录: {path}")
    # (Deleting directory: {path})

    # 遍历目录中的所有项
    # (Iterate over all items in the directory)
    for item in os.listdir(path):
        item_path = f"{path}/{item}"
        try:
            # 如果是目录，则递归调用
            # (If it is a directory, call recursively)
            if os.stat(item_path)[0] & 0x4000:  # Check if it's a directory
                delete_directory(item_path)
            # 如果是文件，则直接删除
            # (If it is a file, delete it directly)
            else:
                os.remove(item_path)
        except Exception as e:
            print(f"删除 {item_path} 时出错: {e}")
            # (Error deleting {item_path}: {e})

    # 删除现在为空的目录
    # (Delete the now-empty directory)
    try:
        os.rmdir(path)
        print(f"已成功删除目录: {path}")
        # (Successfully deleted directory: {path})
    except Exception as e:
        print(f"删除目录 {path} 时出错: {e}")
        # (Error deleting directory {path}: {e})
def main():
    try:
        # 初始化设备 / Initialize devices
        sensor = init_sensor()
        init_display()
        sensor.run()
        #delete_directory(SAVE_PATH_WHITE)
        # 创建白色和黑色柱子的文件夹
        ensure_dir(SAVE_PATH_WHITE)
        ensure_dir(SAVE_PATH_BLACK)
        print("初始化完成，请按动BOOT键进行拍照。")
        print("当前默认保存路径: " + SAVE_PATH_WHITE + " (白色柱子)")
        i=0
        # 标志位，用于切换保存路径
        save_to_white = True

        clock = time.clock()

        while True:
            clock.tick()
            img = sensor.snapshot()

            if key.is_pressed():
                # 确定当前要使用的保存路径
               current_path = SAVE_PATH_WHITE if save_to_white else SAVE_PATH_BLACK
               # 3. 生成一个独一无二的文件名（基于当前时间戳）
               timestamp = time.ticks_us() % 10000
               file_name = current_path + "/img_" + str(timestamp) + ".jpg"
               # 4. 保存图像到SD卡
               img.save(file_name, quality=95)
               # 中文 - 使用翠绿色
               snum="save"+str(i)
               img.draw_string_advanced(245, 240, 30,snum, color=(0, 255, 127))
               i+=1
            fps = clock.fps()
            print(fps)
            Display.show_image(img)

    except KeyboardInterrupt as e:
        print("用户中断 / User interrupted: ", e)
    except Exception as e:
        print(f"发生错误 / Error occurred: {e}")
    finally:
        if 'sensor' in locals() and isinstance(sensor, Sensor):
            sensor.stop()
        Display.deinit()
        MediaManager.deinit()

if __name__ == "__main__":
    main()
