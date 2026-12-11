# bmstoolzte
console monitoring zte battery via rs484 modbus rtu

# Kompilasi menggunakan clang++ (standar C++17)
clang++ -std=c++17 -O2 -Wall -Wextra bms_tool_m2.cpp -o bms_tool_m2 -lpthread

# Kompilasi mingw:
g++ -std=c++17 -O2 -Wall -Wextra bms_tool_wm3.cpp -o bms_tool_wm3.exe

# Aplikasi siap pakai ada di zip, download sesuai OS yang dipakai
# Jalankan Aplikasi di terminal mac atau power shell windows (menggunakan config.ini di folder aktif)
./bms_tool

# Atau jalankan dengan disertakan lokasinya seperti berikut:
./bms_tool /path/ke/config.ini

# versi 1: deteksi 1 unit baterai (mac)
# versi 2: optimasi kecepatan membaca (mac)
# versi m2: multi baterai di deteksi di awal start-up (mac)
# versi m3: penggabungan pembacaan register, usb-serial stabil online, tampilan (mac)
# versi wm3: versi m3 (windows)
# versi m4: tambahan setting arus max discharge dan mode discharge
