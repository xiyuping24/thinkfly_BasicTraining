import torch
import train
from torchvision import datasets
from torchvision.transforms import v2

device = torch.accelerator.current_accelerator() if torch.accelerator.is_available() else 'cpu'
print(device)
'''获取训练用的GPU对象'''

model = train.NeuralNetwork().to(device) #新建我们在train文件中定义的神经网络对象
print('enter the path that you save your model : (empty line means that it lies on desktop)')
model_path = input('>')
if model_path == '':
    model_path = "C:/Users/ASUS/Desktop/my_model.pth"

model.load_state_dict(torch.load(model_path, weights_only=True))


'''导入测试数据集'''
test_data = datasets.FashionMNIST(
        root = "data",
        train=  False,
        download= True,
        transform=v2.Compose([v2.ToImage(),v2.ToDtype(torch.float32,scale= True)])
    )

classes = [
    "T-shirt/top",
    "Trouser",
    "Pullover",
    "Dress",
    "Coat",
    "Sandal",
    "Shirt",
    "Sneaker",
    "Bag",
    "Ankle boot",
]

model.eval() #将模型置为推理模式

x,y = test_data[0][0],test_data[0][1]
#也可以多换几组数据试试玩，test_data是一个元组，第一维是数据对象，
# 第二维是标签对象，然后数据对象是28乘28灰度图像

with torch.no_grad():
    x = x.to(device)
    #将推理用的样本移动到device设备上

    prediction = model(x)
    print(prediction.shape)
    prediction = classes[prediction[0].argmax(0)]
    actual = classes[y]
    print(f'Predicted: "{prediction}", Actual: "{actual}"')
