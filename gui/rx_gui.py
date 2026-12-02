"""
Underwater MI Messaging System - Receiver GUI
Displays characters received from the decoder STM32 (NUCLEO-F401RE) over USB serial.
"""

import tkinter as tk
import serial
import threading

PORT = 'COM12'      # receiver board's COM port (check Device Manager)
BAUD = 9600         # must match USART2 on the STM32

ser = serial.Serial(PORT, BAUD, timeout=1)


def receive_data():
    """Background thread: read one byte at a time and append it to the text box."""
    while True:
        char = ser.read().decode(errors='ignore')
        if char:
            log_message(char)


def log_message(message):
    output_text.insert(tk.END, message)
    output_text.see(tk.END)


def clear_messages():
    output_text.delete('1.0', tk.END)


root = tk.Tk()
root.title("Underwater Communication Message App")
root.geometry("500x350")
root.configure(bg="#ADD8E6")

tk.Label(root, text="Welcome to Underwater Communication Message App",
         font=("Arial", 14, "bold"), bg="#ADD8E6", fg="darkgreen").pack(pady=10)

output_text = tk.Text(root, height=10, width=60, font=("Arial", 10))
output_text.pack(pady=10)

tk.Button(root, text="Clear", font=("Arial", 10), command=clear_messages,
          bg="red", fg="white").pack(pady=5)

# Read serial in the background so the window stays responsive
threading.Thread(target=receive_data, daemon=True).start()

root.mainloop()
ser.close()
