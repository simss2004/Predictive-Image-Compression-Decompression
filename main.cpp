#include <iostream>
#include <fstream>
#include <vector>
#include <cmath>
#include <bitset>
#include <string>
#include <cstdint>
#include <algorithm>
#include <chrono>
#include <iomanip>


using namespace std;

class BitStream {
public:
    vector<uint8_t> data;

private:
    uint8_t current_byte = 0;
    int bits_filled = 0;

    size_t read_byte_index = 0;
    int read_bit_index = 8;

public:
    void write_bits(uint64_t value, int num_bits) {
        for (int i = num_bits - 1; i >= 0; --i) {
            int bit = (value >> i) & 1;
            current_byte = (current_byte << 1) | bit;
            bits_filled++;
            if (bits_filled == 8) {
                data.push_back(current_byte);
                bits_filled = 0;
                current_byte = 0;
            }
        }
    }

    void flush() {
        if (bits_filled > 0) {
            current_byte <<= (8 - bits_filled);
            data.push_back(current_byte);
            bits_filled = 0;
            current_byte = 0;
        }
    }

    uint64_t read_bits(int num_bits) {
        uint64_t value = 0;
        while (num_bits > 0) {
            if (read_byte_index >= data.size()) return value; // konec
            int bits_left_in_byte = read_bit_index;
            int bits_to_read = min(bits_left_in_byte, num_bits);
            uint8_t mask = ((1 << bits_to_read) - 1) << (bits_left_in_byte - bits_to_read);
            value = (value << bits_to_read) | ((data[read_byte_index] & mask) >> (bits_left_in_byte - bits_to_read));
            read_bit_index -= bits_to_read;
            num_bits -= bits_to_read;
            if (read_bit_index == 0) {
                read_byte_index++;
                read_bit_index = 8;
            }
        }
        return value;
    }

    void reset_read() {
        read_byte_index = 0;
        read_bit_index = 8;
    }

    size_t size_in_bytes() const { return data.size(); }
};


int predict(const vector<uint8_t>& pixels, int x, int y, int width) {
    if (y == 0 && x == 0) return pixels[0];
    if (y == 0) return pixels[y*width + x-1]; // leva sosednja
    if (x == 0) return pixels[(y-1)*width];   // zgornja sosednja

    int a = pixels[y*width + x-1];        // leva
    int b = pixels[(y-1)*width + x];      // zgornja
    int c = pixels[(y-1)*width + x-1];    // diagonalna

    if (c >= max(a, b)) return min(a, b);
    if (c <= min(a, b)) return max(a, b);
    return a + b - c;
}

vector<uint8_t> compress(const vector<uint8_t>& pixels, int height, int width) {
    int n = height * width;
    vector<int> epsilon(n);

    // 1. Izračun napovednih napak (JPEG-LS)
    for (int y = 0; y < height; ++y) {
        for (int x = 0; x < width; ++x) {
            int pred = predict(pixels, x, y, width);
            epsilon[y*width + x] = pixels[y*width + x] - pred;
        }
    }

    // 2. Pretvorba v N_i (prepletanje)
    vector<long long> N(n);
    N[0] = epsilon[0];
    for (int i = 1; i < n; ++i) {
        if (epsilon[i] >= 0) N[i] = 2LL * epsilon[i];
        else                 N[i] = 2LL * abs(epsilon[i]) - 1;
    }

    // 3. Kumulativna vsota C_i
    vector<long long> C(n);
    C[0] = N[0];
    for (int i = 1; i < n; ++i) {
        C[i] = C[i-1] + N[i];
    }

    // 4. Priprava bitov
    BitStream bs;

    // Glava: višina (16 bit), C0 (8 bit), Cn-1 (32 bit), n (32 bit)
    bs.write_bits(height, 16);
    bs.write_bits(C[0] & 0xFF, 8);
    bs.write_bits(C[n-1] & 0xFFFFFFFF, 32);
    bs.write_bits(n, 32);

    // 5. Interpolativno kodiranje (IC)
    auto IC = [&](auto&& self, int L, int H) -> void {
        if (H - L <= 1) return;
        if (C[H] == C[L]) return;

        int m = (H + L) / 2;
        int diff = C[H] - C[L] + 1;
        int g = ceil(log2(diff));
        bs.write_bits(C[m] - C[L], g);

        if (L < m) self(self, L, m);
        if (m < H) self(self, m, H);
    };

    IC(IC, 0, n-1);

    bs.flush();
    vector<uint8_t> result(bs.data.begin(), bs.data.end());

    return result;
}

vector<uint8_t> decompress(const vector<uint8_t>& compressed) {
    BitStream bs;
    bs.data = compressed;
    bs.reset_read();

    // 1. Preberemo glavo
    int height = bs.read_bits(16);
    long long c0 = bs.read_bits(8);
    long long cn = bs.read_bits(32);
    int n = bs.read_bits(32);
    int width = n / height;

    // 2. Inicializiramo C
    vector<long long> C(n);
    C[0] = c0;
    for (int i = 1; i < n; ++i) C[i] = cn; // začetna vrednost

    // 3. Dekodiranje interpolativnega kodiranja
    auto DEIC = [&](auto&& self, int L, int H) -> void {
        if (H - L <= 1) return;

        if (C[L] == C[H]) {
            for (int i = L+1; i < H; ++i) C[i] = C[L];
            return;
        }

        int m = (H + L) / 2;
        int diff = C[H] - C[L] + 1;
        int g = ceil(log2(diff));
        long long val = bs.read_bits(g);
        C[m] = C[L] + val;

        if (L < m) self(self, L, m);
        if (m < H) self(self, m, H);
    };

    DEIC(DEIC, 0, n-1);

    // 4. Izračun N_i in epsilon
    vector<int> epsilon(n);
    epsilon[0] = C[0];
    for (int i = 1; i < n; ++i) {
        long long Ni = C[i] - C[i-1];
        if (Ni % 2 == 0) epsilon[i] = Ni / 2;
        else             epsilon[i] = -((Ni + 1) / 2);
    }

    // 5. Inverzna napoved
    vector<uint8_t> pixels(n);
    pixels[0] = epsilon[0];
    for (int y = 0; y < height; ++y) {
        for (int x = 0; x < width; ++x) {
            int idx = y * width + x;
            if (idx == 0) continue;

            int pred = predict(pixels, x, y, width);
            pixels[idx] = pred + epsilon[idx];
        }
    }

    return pixels;
}

vector<uint8_t> read_bmp(const string& filename, int& width, int& height) {
    ifstream file(filename, ios::binary);
    if (!file) { cerr << "Ne morem odpreti " << filename << endl; exit(1); }

    uint8_t header[54];
    file.read((char*)header, 54);

    width  = *(int*)&header[18];
    int bmp_height = *(int*)&header[22];
    bool top_down = bmp_height < 0;
    height = abs(bmp_height);

    int padding = (4 - (width % 4)) % 4;
    vector<uint8_t> pixels(width * height);

    file.seekg(54);
    for (int y = 0; y < height; ++y) {
        int row = top_down ? y : (height - 1 - y);
        for (int x = 0; x < width; ++x) {
            uint8_t val;
            file.read((char*)&val, 1);
            pixels[row * width + x] = val;
        }
        file.seekg(padding, ios::cur);
    }
    return pixels;
}

void write_bmp(const string& filename, const vector<uint8_t>& pixels, int width, int height, bool top_down=false) {
    ofstream file(filename, ios::binary);
    if (!file) { cerr << "Ne morem napisati " << filename << endl; return; }

    int padding = (4 - (width % 4)) % 4;
    uint32_t pixel_data_offset = 54 + 256 * 4;
    uint32_t filesize = pixel_data_offset + (width + padding) * height;

    uint8_t header[54] = {0};
    header[0] = 'B'; header[1] = 'M';
    *(uint32_t*)&header[2]  = filesize;
    *(uint32_t*)&header[10] = pixel_data_offset;
    *(uint32_t*)&header[14] = 40;
    *(uint32_t*)&header[18] = width;
    *(int32_t*)&header[22] = top_down ? -height : height;
    *(uint16_t*)&header[26] = 1;
    *(uint16_t*)&header[28] = 8;
    *(uint32_t*)&header[34] = (width + padding) * height;

    file.write((char*)header, 54);

    for (int i = 0; i < 256; ++i) {
        uint8_t pal[4] = { (uint8_t)i, (uint8_t)i, (uint8_t)i, 0 };
        file.write((char*)pal, 4);
    }

    uint8_t pad[3] = {0, 0, 0};
    for (int y = 0; y < height; ++y) {
        int row = top_down ? y : (height - 1 - y);
        for (int x = 0; x < width; ++x) {
            uint8_t val = pixels[row * width + x];
            file.write((char*)&val, 1);
        }
        file.write((char*)pad, padding);
    }
}


int main() {
    cout << "Izberi opcijo:\n";
    cout << "1. Kompresija/dekompresija ene slike\n";
    cout << "2. Avtomatski test 10 slik\n";
    int choice;
    cin >> choice;

    if (choice == 1) {
        string input_file;
        cout << "Vnesi ime BMP datoteke: ";
        cin >> input_file;

        int w, h;
        auto original = read_bmp(input_file, w, h);

        auto start = chrono::high_resolution_clock::now();
        auto compressed = compress(original, h, w);
        auto end = chrono::high_resolution_clock::now();
        double compress_time = chrono::duration<double>(end - start).count();

        ofstream fout("compressed.bin", ios::binary);
        fout.write((char*)compressed.data(), compressed.size());
        fout.close();

        cout << "Kompresirano: " << compressed.size() << " bajtov, "
             << "stopnja kompresije: "
             << 100.0 * compressed.size() / original.size() << "%\n";

        start = chrono::high_resolution_clock::now();
        auto decompressed = decompress(compressed);
        end = chrono::high_resolution_clock::now();
        double decompress_time = chrono::duration<double>(end - start).count();

        write_bmp("output.bmp", decompressed, w, h);

        cout << "Dekompresija koncana. Shranjeno output.bmp\n";
        cout << "Cas kompresije: " << compress_time << " s, "
             << "Cas dekompresije: " << decompress_time << " s\n";
    }
    else if (choice == 2) {
        vector<string> files = {
            "Man.bmp","Mango.bmp","Mercury.bmp","Monarch.bmp","Mushrooms.bmp",
            "Parrots.bmp","Lena.bmp","Pens.bmp","Peppers.bmp","Rainier.bmp"
        };

        cout << left << setw(15) << "Datoteka"
             << setw(15) << "Velikost orig"
             << setw(20) << "Velikost stisnjena"
             << setw(15) << "Razmerje"
             << setw(15) << "Cas kompresije"
             << setw(15) << "Cas dekompresije" << "\n";

        for (auto &file : files) {
            int w, h;
            auto original = read_bmp(file, w, h);

            auto start = chrono::high_resolution_clock::now();
            auto compressed = compress(original, h, w);
            auto end = chrono::high_resolution_clock::now();
            double compress_time = chrono::duration<double>(end - start).count();

            start = chrono::high_resolution_clock::now();
            auto decompressed = decompress(compressed);
            end = chrono::high_resolution_clock::now();
            double decompress_time = chrono::duration<double>(end - start).count();

            write_bmp("output.bmp", decompressed, w, h);

            cout << left << setw(15) << file
                 << setw(15) << original.size()
                 << setw(20) << compressed.size()
                 << setw(15) << fixed << setprecision(2)
                 << (double)original.size()/compressed.size()
                 << setw(15) << compress_time
                 << setw(15) << decompress_time << "\n";
        }
    }

    else {
        cout << "Neveljavna izbira!\n";
    }

    return 0;
}
