# vision — 图像分类入门（PyTorch + FashionMNIST）

一个小的深度学习图像分类项目：用 PyTorch 训练一个全连接神经网络，识别 FashionMNIST 服装图片（28×28 灰度图，共 10 个类别）。对深度学习，机器视觉有兴趣的同学可以看着玩玩

## 目录结构

```
vision/
├── src/
│   ├── train.py            # 训练脚本：定义模型、加载数据、训练、画曲线、保存权重
│   └── reload&classify.py  # 推理脚本：加载已训练权重，对单张图片做分类
├── data/                   # FashionMNIST 数据集（首次运行自动下载到这里）
├── models/                 # 保存训练好的模型权重（.pth）
├── outputs/                # 训练过程产出的曲线图（loss / 准确率）
└── README.md
```

> `models/` 和 `outputs/` 里目前已经有一份示例产出（`my_model.pth`、两张曲线图），是作者训练时生成的。

## 快速上手

### 1. 环境准备

需要 Python 3 以及以下库（代码用到了 `torch.accelerator`，建议 PyTorch ≥ 2.5）：

```bash
pip install torch torchvision matplotlib
```

### 2. 训练

在 `vision/` 目录下运行（**必须在 `vision/` 下**，因为代码里 `root="data"` 是相对路径）：

```bash
cd vision
python src/train.py
```
直接在vscode中进入train.py文件，点运行键就行了，可以观察命令行输出

脚本会：

1. 自动下载 FashionMNIST 到 `data/`（仅首次需要下载）；
2. 训练 100 个 epoch，打印每个 batch 的 loss 和每个 epoch 的测试准确率；
3. 生成 `training_loss.png`、`training_accuracy.png` 曲线图；
4. 提示输入模型保存路径，**直接回车**默认保存到桌面 `C:/Users/ASUS/Desktop/my_model.pth`。

### 3. 加载模型做推理

```bash
python "src/reload_and_classify.py"
```
在vscode中进入reload_and_classify.py，点击运行键

将加载训练好的权重参数，对测试集第一张图做分类，打印 `Predicted`（预测类别）和 `Actual`（真实类别）。

## 原理讲解

### 数据集：FashionMNIST

- 60000 张训练图 + 10000 张测试图，每张是 28×28 的灰度图（像素值 0~255），共 10 类服装。
- `v2.ToImage()` 把图片转成张量；`v2.ToDtype(torch.float32, scale=True)` 转成 float 并归一化到 [0,1]
- `DataLoader` 把数据按 `batch_size`（这里 64）分成小批喂给模型，一次算 64 张而不是 1 张
  作为拓展内容，读者可以尝试更换其他数据集或自己构建数据集，对数据集的要求依据模型架构而定，模型架构详见train中定义的NeuralNetWork类。请阅读模型输入数据形状，输出标签种类个数和中间隐藏层的节点数。该模型是传统神经网络，读者可以通过编辑NeuralNetWork类中Sequetial函数，去除flatten步骤等操作将其升级成卷积神经网络，对图像识别更加主流。

### 2. 模型架构：MLP

结构为 `784 → 512 → 512 → 10`：

- `Flatten` 把 28×28 = 784 的图片拉平成一维向量；
- 两层 `Linear + ReLU` 做非线性映射，ReLU 让网络能学到非线性关系；
- 最后一层 `Linear(512, 10)` 输出 10 个分数（logits），分别对应 10 个类别。

### 3. 前向传播

`forward(x)` 定义输入如何经历层，给出输出。`model(x)` 实际调用的是 `__call__`，它内部会经历 `forward`函数，得到 logits，即原始输出。

### 4. 损失函数：交叉熵

`CrossEntropyLoss` 内部先做 softmax（把 logits 变成概率，即所谓置信度），再算交叉熵，衡量「预测概率分布」和「真实标签」之间的差距。损失越小，说明预测越接近正确答案。训练的目标就是让这个值不断变小。

### 5. 反向传播与优化器

一个训练 step 的三步：

```python
loss.backward()        # 自动求每个参数的梯度（链式法则）
optimizer.step()       # 按梯度更新参数：w = w - lr * grad，lr被称为学习率
optimizer.zero_grad()  # 清空上一轮的梯度，在下一轮反向传播重新计算出来
```

这里用的是 SGD（随机梯度下降），`lr=1e-3` 是学习率，控制每次更新的步长。

### 6. 训练 / 测试

- `model.train()` / `model.eval()`：切换训练/推理模式，本质是操纵对象的内部状态参量
- 测试时用 `torch.no_grad()` 关闭梯度计算，仅推理。
- `prediction.argmax(1)`：取每张图置信度最高的那个类别作为预测结果。

### 7. 模型的保存与加载

- `torch.save(model.state_dict(), path)` 只保存权重（不含网络结构），体积小。
- 加载时要先建一个**结构完全相同**的模型，再 `load_state_dict` 把权重填进去：

模型 = 架构 + 参数

```python
model = NeuralNetwork()
model.load_state_dict(torch.load(path, weights_only=True))
```

## 注意事项

- **相对路径**：请在 `vision/` 目录下运行脚本，否则 `data/` 会跑到别的位置。

## 可以尝试的改动

- 改网络结构（如 `784 → 256 → 10`），增减隐藏层，观察准确率变化；
  更改训练epoch数量，观察loss下降，准确率上升的过程，以及其数值变化速率。
