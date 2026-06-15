set terminal pngcairo size 800,600 font 'Arial,10'
set output 'inverse_test2.png'
set title 'Inverse Test 2: Non-uniform Nodes'
set xlabel 'x'
set ylabel 'y'
set grid
plot 'data_forward.txt' with lines lw 2 title 'y(x) forward', 'data_inverse_points.txt' with points pt 7 ps 1.5 lc rgb 'red' title 'inverse(y) -> x'
