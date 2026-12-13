from torchvision import datasets
from torch.utils.data import DataLoader
import torch
from torchvision.transforms import v2
import matplotlib.pyplot

class NeuralNetwork(torch.nn.Module):
    def __init__(self) -> None:
        super().__init__()
        self.flatten = torch.nn.Flatten()
        self.liner_relu_stack = torch.nn.Sequential(
            torch.nn.Linear(28*28,512),
            torch.nn.ReLU(),
            torch.nn.Linear(512,512),
            torch.nn.ReLU(),
            torch.nn.Linear(512,10)
        )
    def forward(self, x):
        x = self.flatten(x)
        logits = self.liner_relu_stack(x)
        return logits

if __name__ == '__main__':
    training_data = datasets.FashionMNIST(
        root="data",
        train=True,
        download=True,
        transform=v2.Compose([v2.ToImage(), v2.ToDtype(torch.float32, scale=True)]),
    )

    test_data = datasets.FashionMNIST(
        root = "data",
        train=  False,
        download= True,
        transform=v2.Compose([v2.ToImage(),v2.ToDtype(torch.float32,scale= True)])
    )

    batch_size = 64

    train_dataloader = DataLoader(training_data, batch_size= batch_size)
    test_dataloader = DataLoader(test_data, batch_size=batch_size)

    for x,y in test_dataloader:
        print(f'shape of x = {x.shape}')
        print(f'shape of y = {y.shape}{y.dtype}')
        break

    device = torch.accelerator.current_accelerator() if torch.accelerator.is_available() else 'cpu'
    print(f'using {device} device')


    model = NeuralNetwork().to(device)
    print(model)

    for i in model.parameters():
        print(i)

    loss_func = torch.nn.CrossEntropyLoss()
    optimizer = torch.optim.SGD(model.parameters(), lr=1e-3)

    def train(dataloader:DataLoader, model:NeuralNetwork, 
              loss_func:torch.nn.CrossEntropyLoss, optimizer:torch.optim.SGD):
        size = len(dataloader.dataset)
        model.train()
        '''将模型对象设置为训练模式，不进行实际训练'''
        for batch_id, (x,y) in enumerate(dataloader):
            x,y = x.to(device),y.to(device)
            #将这个batch的数据拷贝到训练设备中

            #compute prediction & prediction error
            predict = model(x)
            #调用model的__call__函数，间接调用forward函数，计算出一组原始预测值
            loss = loss_func(predict, y)

            #backpropagation
            loss.backward() #求loss的各参数梯度并存储
            optimizer.step()
            optimizer.zero_grad()

            loss,current = loss.item(), (batch_id + 1) * len(x)
            print(f'loss = {loss}, {current}/{size}')

    def test(dataloader:DataLoader, model:NeuralNetwork, 
             loss_func:torch.nn.CrossEntropyLoss) -> list:
        size = len(dataloader.dataset)
        num_batches = len(dataloader)
        model.eval()
        test_loss, correct = 0,0
        with torch.no_grad():
            for x,y in dataloader:
                x,y = x.to(device),y.to(device)
                prediction = model(x)
                test_loss += loss_func(prediction, y).item() #假设每个batch一样大
                correct += (prediction.argmax(1) == y).type(torch.float).sum().item()

            test_loss /= num_batches
            correct /= size
        print(f"Test Error: \n Accuracy: {100*correct}%, Avg loss: {test_loss} \n")
        return [test_loss, correct]

    epochs = 100
    loss_in_test = [] #测试集上的loss，第i个元素是第i个epoch后的loss
    test_accuracy = []

    for t in range(epochs):
        print(f"Epoch {t+1}\n-------------------------------")
        train(train_dataloader, model, loss_func, optimizer)
        testloss, testcorrect = test(test_dataloader, model, loss_func)
        loss_in_test.append(testloss)
        test_accuracy.append(testcorrect*100)

    print("Done!")

    x_axe1 = list(range(epochs))
    fig1, ax1 = matplotlib.pyplot.subplots()
    ax1.plot(x_axe1, loss_in_test, label = "test loss")
    matplotlib.pyplot.savefig('training_loss.png', dpi = 300)
    matplotlib.pyplot.show()
    #展示了loss函数随训练epoch数的变化

    fig2, ax2 = matplotlib.pyplot.subplots()
    ax2.plot(x_axe1, test_accuracy, label = "test accuracy")
    matplotlib.pyplot.savefig('training_accuracy.png', dpi = 300)
    matplotlib.pyplot.show()
    #展示了测试集上正确率随训练epoch数的变化

    print('enter the path that you want to save your model : (empty line to save it on desktop)')
    model_path = input('>')
    if model_path == '':
        model_path = "C:/Users/ASUS/Desktop/my_model.pth"
    torch.save(model.state_dict(), model_path)

    '''实际运行时替换成你想要的保存目录'''
    print(f"Saved PyTorch Model State to {model_path}")

