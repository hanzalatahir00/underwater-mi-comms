"""
Underwater MI Messaging System - Transmitter GUI
Sends typed text to the transmitter STM32 (NUCLEO-H723ZG) over USB serial.
Each message is terminated with '\0' so the firmware knows where it ends.
"""

import tkinter as tk
import serial

PORT = 'COM8'       # transmitter board's COM port (check Device Manager)
BAUD = 9600         # must match USART3 on the STM32

ser = serial.Serial(PORT, BAUD, timeout=1)


def send_data():
    text = entry.get()
    if text:
        text = '..' + text
        text += '\n'    # newline so each message shows on its own line at the receiver
        text += '\0'    # end-of-message marker for the firmware
        ser.write(text.encode())
        log_message(f"Sent: {text.strip()}")
        entry.delete(0, tk.END)


def log_message(message):
    output_text.insert(tk.END, message + "\n")
    output_text.see(tk.END)


root = tk.Tk()
root.title("Underwater Communication Message App")
root.geometry("500x300")
root.configure(bg="#ADD8E6")

tk.Label(root, text="Welcome to Underwater Communication Message App",
         font=("Arial", 14, "bold"), bg="#ADD8E6", fg="navy").pack(pady=10)

tk.Label(root, text="Write the text you want to send:",
         font=("Arial", 12), bg="#ADD8E6").pack(pady=5)

entry = tk.Entry(root, width=40, font=("Arial", 12))
entry.pack(pady=5)

tk.Button(root, text="Send Message", command=send_data,
          font=("Arial", 12, "bold"), bg="navy", fg="white").pack(pady=10)

# History of sent messages
output_text = tk.Text(root, height=5, width=60, font=("Arial", 10))
output_text.pack(pady=5)

root.mainloop()
ser.close()
