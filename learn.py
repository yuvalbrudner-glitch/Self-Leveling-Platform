#used this video for reference: https://www.youtube.com/watch?v=Lm8Mn19kyKM
#https://www.youtube.com/watch?v=x1OezXz8KUI 
import sys
import csv
import numpy as np
import pandas as pd
from sklearn.linear_model import LinearRegression
from sklearn.metrics import mean_squared_error, r2_score

#initialize features and labels
FEATS=["pitch", "roll", "gyro_p", "gyro_r", "ax", "ay", "az", "pc_p", "pc_r"]
labels=["wr_p","wr_r"]

#read csv file and return X and Y
paths = sys.argv[1] if len(sys.argv) > 1 else "test2.csv"

df=pd.read_csv(paths)
X = df[FEATS].values
Y = df[labels].values

#split data into training and testing sets
split = int(0.8 * len(X))
X_train, X_test = X[:split], X[split:]
Y_train, Y_test = Y[:split], Y[split:]

#train linear regression model
#essentially uses gaussian elimilation to find the best fit line for the data and then uses the line to predict what the next best option is
#could also have used a neural network but this is a simpler approach
model = LinearRegression().fit(X_train, Y_train)
predictions = model.predict(X_train)

#refit
model = LinearRegression().fit(X_train, Y_train)
W, b = model.coef_, model.intercept_

#join arrays for saving
def array(a):
    return np.concatenate((a.flatten(), b.flatten()))

#make C file for results

#autocompleted
with open("model.h", "w") as f:
    f.write("#ifndef MODEL_H\n")
    f.write("#define MODEL_H\n\n")
    f.write(f"#define NUM_FEATURES = {len(FEATS)};\n")
    f.write(f"#define NUM_OUTPUTS = {len(labels)};\n\n")
    f.write("static const float W[NUM_OUTPUTS][NUM_FEATURES] = {\n")
    for i in range(len(W)):
        f.write("    { " + ", ".join(map(str, W[i])) + " }")
        if i < len(W) - 1:
            f.write(",\n")
        else:
            f.write("\n")
    f.write("};\n\n")
    f.write("const float b[NUM_OUTPUTS] = { " + ", ".join(map(str, b)) + " };\n\n")
    f.write("#endif // MODEL_H\n")

