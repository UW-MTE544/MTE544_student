import matplotlib.pyplot as plt
from utilities import FileReader




def plot_errors(filename="robotPose.csv"):
    
    headers, values=FileReader(filename).read_file()
        
#    angular_data=FileReader("angular.csv")
#    linear_data=FileReader("linear.csv")
#
#
#
#    headers_angular, angular_values=angular_data.read_file()
#    headers_linear, linear_values=linear_data.read_file()
#
#
#    first_stamp=angular_values[0][-1]
#    
#    time_list=[]
#    
#    for ang_value in angular_values:
#        time_list.append(ang_value[-1] - first_stamp)
#        
#
#
#
#    for i in range(0, len(headers_angular) - 1):
#        plt.plot(time_list, [ang[i] for ang in angular_values], label=headers_angular[i]+" angular")
#    
#    for i in range(0, len(headers_linear) - 1):
#        plt.plot(time_list, [lin[i] for lin in linear_values], label=headers_linear[i]+ " linear")
#

    
    time_list=[]
    
    first_stamp=values[0][-1]
    
    for val in values:
        time_list.append(val[-1] - first_stamp)



    for i in range(0, len(headers) - 1):
        plt.plot(time_list, [lin[i] for lin in values], label= headers[i]+ " linear")

    plt.legend()
    plt.grid()

    plt.show()
    
    

if __name__=="__main__":
    import sys
    plot_errors(sys.argv[1] if len(sys.argv) > 1 else "robotPose.csv")