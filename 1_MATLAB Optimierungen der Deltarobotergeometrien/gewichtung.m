x = linspace(0, 0.25,500);
XM=.35/2;
y = exp(-(x.^2) / (2 * (XM / 2)^2));

plot(x,y);
xlabel("Distanz vom Zentrum [m]");
ylabel("Gewichtung")
title("Gewichtung in Abhängigkeit der Distanz")
legend("Normalverteilung $e^{\frac{-x^2}{2 \cdot (0.175/2)^2}}$",Location="northeast", Interpreter="latex", FontSize=12)
grid("on");