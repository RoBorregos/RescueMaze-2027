#pragma once

#include <Arduino.h>
#include <stddef.h>

template <typename T> class arrCustom {
private:
  uint8_t i = 0;
  size_t size;
  T *positions;

public:
  arrCustom(size_t size, T value) {
    this->size = size;
    if (size == 0) {
      positions = nullptr;
      return;
    }
    positions = new T[size];
    for (uint8_t i = 0; i < size; i++) {
      positions[i] = value;
    }
  }
  ~arrCustom() { delete[] positions; }
  arrCustom(const arrCustom &) = delete;
  arrCustom &operator=(const arrCustom &) = delete;

  void set(size_t index, T value) {
    if (index < size) {
      positions[index] = value;
    } else {
      Serial.println("Index out of bounds");
    }
  }
  uint8_t getIndex(T value) {
    for (uint8_t j = 0; j < i; j++) {
      if (positions[j] == value) {
        return j;
      }
    }
    return 255;
  }
  T &getValue(size_t index) const {
    if (index < size) {
      return positions[index];
    } else {
      Serial.println("Index out of bounds");
      return positions[size - 1];
    }
  }
  size_t getSize() const { return size; }
  uint8_t count() const { return i; }
  // just for som arrays using push_back
  void push_back(T position) {
    if (i >= size) {
      T *temp = new T[size + 1];
      for (uint8_t j = 0; j < size; j++) {
        temp[j] = positions[j];
      }
      delete[] positions;
      positions = temp;
      size++;
    }
    positions[i] = position;
    i++;
  }
  void reset() {
    i = 0;
    for (uint8_t j = 0; j < size; j++) {
      positions[j] = T();
    }
  }
};
