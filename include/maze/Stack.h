#pragma once

#include <Arduino.h>

#include "maze/Tile.h"
#include "maze/coord.h"

struct Item {
  coord data;
  Item *next;
};

class Stack {
private:
  Item *topNode;
  uint8_t mark;

public:
  Stack() : topNode(nullptr), mark(0) {}

  ~Stack() {
    while (!empty()) {
      pop();
    }
  }

  void push(coord value) {
    Item *newNode = new Item();
    newNode->data = value;
    newNode->next = topNode;
    topNode = newNode;
    mark++;
  }

  void pop() {
    if (empty()) {
      return;
    }
    Item *temp = topNode;
    topNode = topNode->next;
    delete temp;
    mark--;
  }

  coord top() {
    if (empty()) {
      return kInvalidPosition;
    }
    return topNode->data;
  }

  bool empty() { return topNode == nullptr; }

  void remove(const coord &value) {
    Item **link = &topNode;
    while (*link != nullptr) {
      Item *item = *link;
      if (item->data == value) {
        *link = item->next;
        delete item;
        --mark;
        return;
      }
      link = &item->next;
    }
  }

  uint8_t getSize() { return mark; }

  void clear() {
    while (!empty()) {
      pop();
    }
  }
};
