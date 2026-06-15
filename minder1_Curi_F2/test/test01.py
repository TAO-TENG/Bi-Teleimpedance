#!/usr/bin/env python3

# dict_a = {"test/mqtt_jointstate_1": "JointState", "test/mqtt_jointstate_2": "JointState"}
#
# for item in dict_a:
#     print(f"item = {item}")
#     print(f"item.value = {dict_a[item]}")



# import socket
#
# def nslookup(domain_or_ip):
#     try:
#         # Check if the input is a valid IP address
#         socket.inet_pton(socket.AF_INET, domain_or_ip)
#         # If valid, return the IP address
#         return domain_or_ip
#     except socket.error:
#         # Otherwise, treat it as a domain name
#         try:
#             ip_address = socket.gethostbyname(domain_or_ip)
#             return ip_address
#         except socket.gaierror:
#             return f"Error: '{domain_or_ip}' could not be resolved."
#
# # Example usage
# if __name__ == "__main__":
#     # input_value = "sotarobotics.ddns.net"
#     input_value = "182.153.231.11adssa"
#     result = nslookup(input_value)
#     print(f"Resolved IP: {result}")


MSG_TYPE_MAP = {
    'JointState': "Aaa",
    'String': "aaas",
}

msg_type = "JointStatsse"

if msg_type not in MSG_TYPE_MAP:
    print("not in")
else:
    print("in")


target_keys = MSG_TYPE_MAP.keys()
print(f"target_keys = {target_keys}")

